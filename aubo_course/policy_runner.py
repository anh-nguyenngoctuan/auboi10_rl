"""Một lượt gắp–đặt qua các topic ROS 2, không khởi chạy simulator trong node."""
import csv
import json
import os
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy

from aubo_course.ros_ports import Ports, TimedSample
from aubo_course.kinematics import pose_error, read_joints
from aubo_course.observation import PHASES, SensorBuffer, make_observation
from aubo_course.planner import plan
from aubo_course.policy_node import choose_action, load_policy
from aubo_course.ros_io import RobotIO
from aubo_course.task import move_line, settle, waypoints


class TimedPublisher:
    def __init__(self, publisher, node, entries):
        self.raw = publisher
        self.node = node
        self.entries = entries

    def get_subscription_count(self):
        return self.raw.get_subscription_count()

    def publish(self, msg):
        self.raw.publish(msg)
        now = time.perf_counter()
        self.entries.append((self.node.current_phase, "move_to_publish",
                             1000 * (now - self.node.move_started)))
        if self.node.first_command:
            self.entries.append((self.node.current_phase, "obs_to_first_trajectory",
                                 1000 * (now - self.node.decision_started)))
            self.node.first_command = False


class DemoNode(RobotIO):
    def __init__(self):
        self.last_feedback = None
        self.feedback_intervals = []
        self.joint_history = deque(maxlen=64)
        super().__init__(require_sim_time=False)

    def on_state(self, msg):
        old = self.stamp
        super().on_state(msg)
        if self.stamp > old:
            ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self.joint_history.append(TimedSample(ns, self.received, (self.q.copy(), self.v.copy())))
            wall = time.perf_counter()
            if self.last_feedback is not None:
                last_stamp, last_wall = self.last_feedback
                self.feedback_intervals.append((self.stamp-last_stamp, wall-last_wall))
            self.last_feedback = self.stamp, wall

    def move(self, goal, label):
        self.move_started = time.perf_counter()
        return super().move(goal, label)


def run(n, ports, model, sensor, test, timing, result):
    joints = read_joints(n.meta["source_urdf"])
    if not getattr(n, "SUPPORTS_DURATION_SCALE", False):
        raise ValueError("Cần RobotIO có duration_scale của môi trường Gym")
    # Đợi controller và các topic trong khi launch đang khởi động.
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        n.pump()
        if n.fault:
            raise RuntimeError(n.fault)
        if (n.now() > 0 and n.q is not None and n.publisher.get_subscription_count()
                and len(ports.frames) == 3 and ports.command.get_subscription_count()):
            break
    else:
        raise RuntimeError(f"Timeout khởi động; các pose đã thấy: {list(ports.frames)}")
    n.ready()
    ports.scene()
    if np.max(np.abs(n.q - n.meta["home_q"])) > 0.02:
        raise RuntimeError("Robot chưa ở tư thế home đã cấu hình")
    goal = ports.world_pose("goal")[0][:3, 3].copy()
    # Vùng các tâm đích của bài này. Bàn tâm (0.55, 0), cao 0.30 m.
    if not (0.39 <= goal[0] <= 0.71 and abs(goal[1]) <= 0.31 and abs(goal[2]-0.32) < 0.005):
        raise ValueError("Đích ngoài vùng tâm hộp trên bàn")
    ports.grip(False)
    pick_guess = ports.scene()[1][:3, 3].copy()
    pick_guess[2] = goal[2]  # Hai tâm hộp ở cùng độ cao trên bàn.
    settle(n, ports, pick_guess)
    raw_z = ports.scene()[1][2, 3]
    latest = None
    held = None

    def guard():
        nonlocal latest
        tcp, box, stamp, q, v = ports.synced_sample()
        goal_now = ports.world_pose("goal")[0][:3, 3]
        if np.linalg.norm(goal - goal_now) > 0.001:
            raise RuntimeError("Đích đã đổi trong lượt")
        if held is not None:
            err = pose_error(held, np.linalg.inv(tcp) @ box)
            if (ports.state != "attached" or np.linalg.norm(err[:3]) > 0.005
                    or np.linalg.norm(err[3:]) > np.deg2rad(3)):
                raise RuntimeError("Vật trượt hoặc mất xác nhận gắn")
        sensor.push(dict(stamp=stamp, q=q, v=v, p=box[:3, 3],
                         attached=ports.state == "attached"))
        latest = sensor.read(n.now())

    n.guard = guard
    def observation_sample():
        end = time.monotonic() + 5
        while time.monotonic() < end:
            n.pump()
            n.check()
            if latest is not None:
                return latest
        raise RuntimeError("Timeout chờ quan sát policy")

    first = observation_sample()
    initial_z = first["p"][2]
    pick = first["p"].copy()
    heights = {first["stamp"]: initial_z}
    end = time.monotonic() + 5
    while len(heights) < 10 and time.monotonic() < end:
        s = observation_sample()
        heights[s["stamp"]] = s["p"][2]
    if len(heights) < 10:
        raise RuntimeError("Thiếu 10 mẫu Z phân biệt")
    pick[2] = np.mean(list(heights.values()))
    if test == "remote_grasp":
        ports.grip(True)
        raise RuntimeError("TEST FAILED: gắn được từ xa")
    if test == "joint_limit":
        invalid = n.q.copy()
        invalid[0] = n.upper[0] + 0.1
        plan(n.q, invalid, n.lower, n.upper)
        raise RuntimeError("TEST FAILED: planner nhận góc vượt giới hạn")

    previous = np.zeros(3, dtype=np.float32)
    for i, phase in enumerate(PHASES):
        n.current_phase = result["phase"] = phase
        sample = observation_sample()
        n.decision_started = time.perf_counter()
        n.first_command = True
        obs = make_observation(sample, goal, i, previous, initial_z)
        start = time.perf_counter()
        a = choose_action(model, obs)
        timing.append((phase, "predict", (time.perf_counter()-start)*1000))
        n.duration_scale = 1.5 + 0.5 * float(a[2])
        shift = np.array([0.001*a[0], 0.001*a[1], 0.0])
        result["decisions"].append(dict(phase=phase, obs=obs.tolist(), action=a.tolist(),
                                        scale=n.duration_scale))
        print("PHASE", phase, "action", a, "scale", n.duration_scale, flush=True)
        if i == 0:
            points = waypoints(pick + shift, goal)
            move_line(n, ports, joints, points["above_pick"], "above_pick")
            move_line(n, ports, joints, points["pick"], "descend")
        elif i == 1:
            n.dwell(0.2 * n.duration_scale)
            ports.grip(True)
            tcp, box = ports.scene()
            held = np.linalg.inv(tcp) @ box
        elif i == 2:
            move_line(n, ports, joints, points["lift"], "lift")
            n.dwell(0.3)
            if ports.scene()[1][2, 3] - raw_z < 0.10:
                raise RuntimeError("Hộp chưa nâng đủ 10 cm")
        elif i == 3:
            move_line(n, ports, joints, points["above_goal"] + shift, "transfer")
        elif i == 4:
            move_line(n, ports, joints, points["place"] + shift, "lower")
            n.dwell(0.2)
            held = None
            ports.grip(False)
            settle(n, ports, goal)
        else:
            move_line(n, ports, joints, points["retreat"], "retreat")
            result["final"] = settle(n, ports, goal)
            if ports.state != "detached":
                raise RuntimeError("Chưa xác nhận nhả")
        previous = a.copy()
        if test == "drop_joint" and i == 0:
            n.drop_after = time.monotonic()
            n.dwell(1.2)  # Đang đứng yên; chờ watchdog phát hiện mất phản hồi.
            raise RuntimeError("TEST FAILED: không phát hiện mất phản hồi khớp")


def main():
    rclpy.init()
    n = None
    result = {"status": "failed", "phase": "START", "decisions": []}
    timing = []
    dest = Path(os.environ["AUBO_DEMO_OUTPUT"])
    try:
        n = DemoNode()
        model = load_policy(n.declare_parameter("model_path", "").value)
        profile = json.loads(n.declare_parameter("sensor_profile", "{}").value)
        sim_clock = bool(n.get_parameter("use_sim_time").value)
        inject = n.declare_parameter("simulate_sensor_effects", sim_clock).value
        if inject and not sim_clock:
            raise ValueError("Nhiễu và trễ giả lập chỉ dùng với đồng hồ mô phỏng")
        domain = profile["domain"] if inject else dict(sigma_q=0, sigma_v=0, sigma_p=0, delay=0)
        sensor = SensorBuffer(np.random.default_rng(profile.get("sensor_seed", 0)), domain)
        result.update(use_sim_time=sim_clock, simulate_sensor_effects=inject)
        test = n.declare_parameter("fault_test", "none").value
        result.update(seed=profile.get("seed"), fault_test=test)
        ports = Ports(n)
        n.publisher = TimedPublisher(n.publisher, n, timing)
        start = time.perf_counter()
        choose_action(model, np.zeros(34, dtype=np.float32))  # Chỉ làm nóng, bỏ đầu ra.
        timing.append(("START", "warmup", 1000*(time.perf_counter()-start)))
        result["joint_logs"] = str(n.output)
        run(n, ports, model, sensor, test, timing, result)
        result["status"] = "success"
    except (Exception, KeyboardInterrupt) as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
        print("HALT", result["phase"], result["error"], flush=True)
        raise
    finally:
        try:
            dest.mkdir(exist_ok=True, parents=True)
            (dest/"result.json").write_text(json.dumps(result, indent=2, ensure_ascii=False))
            with (dest/"timing.csv").open("w", newline="") as f:
                w = csv.writer(f)
                w.writerow(("phase", "metric", "wall_ms"))
                w.writerows(timing)
            print("DEMO", result["status"], dest, flush=True)
        finally:
            if n is not None:
                try:
                    with (dest/"feedback.csv").open("w", newline="") as f:
                        w = csv.writer(f)
                        w.writerow(("source_interval_sim_s", "callback_interval_wall_s"))
                        w.writerows(n.feedback_intervals)
                    n.save()
                finally:
                    n.destroy_node()
            rclpy.try_shutdown()