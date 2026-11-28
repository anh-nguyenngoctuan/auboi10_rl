"""Adapter Gazebo thật cho Gym; mỗi reset khởi động một launch riêng."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from datetime import datetime
import numpy as np
import rclpy
from aubo_course.domain import create_case
from aubo_course.observation import SensorBuffer, PHASES
from aubo_course.reward import trace_cost
from aubo_course.kinematics import read_joints, pose_error
from aubo_course.ros_io import RobotIO, pause_sim
from aubo_course.sim_io import SimIO
from aubo_course.task import waypoints, move_line, settle


class GazeboBackend:
    def __init__(self, source, gui=False):
        # Runner phải đặt hai biến này TRƯỚC khi import backend/rclpy.
        if os.environ.get('ROS_DOMAIN_ID') != '73' or not os.environ.get('GZ_PARTITION'):
            raise RuntimeError('Chạy qua examples.run_environment để cách ly ROS/Gazebo')
        self.source = Path(source).expanduser().resolve()
        self.project = Path(__file__).resolve().parents[1]
        self.gui = gui
        self.node = self.sim = self.process = self.launch_log = None
        self.owns_ros = False
        self.sensor = self.latest = None
        self.run = None

    def reset(self, domain, sensor_seed):
        self.close()
        self.final = None
        self.run = self.project / 'runs/gym_episodes' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.run.mkdir(parents=True, exist_ok=False)
        assets = self.run / 'assets'
        self.case = create_case(self.source, assets, domain)
        (self.run / 'domain.json').write_text(json.dumps(
            dict(domain, sensor_seed=sensor_seed), indent=2), encoding='utf-8')
        self.launch_log = (self.run / 'launch.log').open('w', encoding='utf-8')
        try:
            self.process = subprocess.Popen([
                'ros2', 'launch', 'aubo_student', 'sim.launch.py',
                'gui:=' + str(self.gui).lower(), 'assets:=' + str(assets),
            ], cwd=self.project, stdout=self.launch_log, stderr=subprocess.STDOUT,
                start_new_session=True)
            os.environ['AUBO_ASSET_DIR'] = str(assets)
            if rclpy.ok():
                raise RuntimeError('Cần tiến trình Python mới, chưa khởi tạo rclpy bên ngoài')
            rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
            self.owns_ros = True
            self.node = RobotIO()
            if not getattr(self.node, 'SUPPORTS_DURATION_SCALE', False):
                raise RuntimeError('RobotIO chưa hỗ trợ duration_scale.')
            old = self.node.output
            self.node.output = self.run
            if old.is_dir() and not any(old.iterdir()):
                old.rmdir()
            self.sim = SimIO(self.node)
            self.node.ready()
            self.sim.ready()
            if not np.allclose(self.sim.world_pose('base_link')[0], np.eye(4), atol=1e-5):
                raise RuntimeError('Cần base_link trùng world')
            if np.max(np.abs(self.node.q - self.node.meta['home_q'])) > .02:
                raise RuntimeError('Reset không ở home')
            self.sim.detach()
            settle(self.node, self.sim, np.array(self.case['pick_center']))
            self.joints = read_joints(self.node.meta['source_urdf'])
            self.true_initial_z = float(self.sim.scene()[1][2, 3])
            self.sensor = SensorBuffer(np.random.default_rng(sensor_seed), domain)
            self.latest = None
            original_guard = self.node.guard

            def guard():
                if original_guard is not None:
                    original_guard()
                _, box = self.sim.scene()
                _, stamp, _ = self.sim.world_pose('task_box')
                self.sensor.push({
                    'stamp': min(stamp, self.node.stamp),
                    'q': self.node.q.copy(), 'v': self.node.v.copy(),
                    'p': box[:3, 3].copy(), 'attached': self.sim.state == 'attached',
                })
                sample = self.sensor.read(self.node.now())
                if sample is not None:
                    self.latest = sample

            self.node.guard = guard
            self.base_guard = guard
            self.node.dwell(.25)
            sample = self.observe()
            # Hình học tác vụ dùng phép đo hộp đã qua adapter, không lấy truth thay thế.
            # Hộp đã nằm yên sau settle(). Lấy 10 mẫu Z khác timestamp
            # để một mẫu nhiễu không quyết định toàn bộ độ cao gắp.
            z_samples = [float(sample["p"][2])]
            last_stamp = sample["stamp"]
            deadline = time.monotonic() + 5.0

            while len(z_samples) < 10:
                if time.monotonic() >= deadline:
                    raise RuntimeError("Không nhận đủ 10 mẫu Z mới khi reset")

                new_sample = self.observe()
                if new_sample["stamp"] > last_stamp:
                    z_samples.append(float(new_sample["p"][2]))
                    last_stamp = new_sample["stamp"]

            # Giữ X, Y như trước. Chỉ lọc chiều cao dùng để lập waypoint.
            self.pick_observed = sample["p"].copy()
            self.pick_observed[2] = float(np.mean(z_samples))

            print(
                f"PICK Z | mẫu đầu={1000 * z_samples[0]:.2f} mm"
                f" | trung bình 10 mẫu={1000 * self.pick_observed[2]:.2f} mm",
                flush=True,
            )
            self.points = waypoints(self.pick_observed, self.case['goal_center'])
            self.task_start = self.node.now()
            print('RESET OK:', self.run, flush=True)
            return sample, np.array(self.case['goal_center'])
        except Exception:
            self.close()
            raise  # Lỗi cài đặt/reset không biến thành episode giả.

    def observe(self):
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            self.node.pump()
            self.node.check()
            if self.latest is not None:
                return self.latest
        raise RuntimeError('Không nhận được quan sát sau noise/delay')

    def distance_to(self, phase):
        tcp, box = self.sim.scene()
        if phase in (3, 4):
            goal = np.array(self.case['goal_center'])
            if phase == 3:
                return float(np.linalg.norm(box[:2, 3] - goal[:2]))
            return float(np.linalg.norm(box[:3, 3] - goal))
        key = {0: 'pick', 1: 'pick', 2: 'lift', 5: 'retreat'}[phase]
        return float(np.linalg.norm(tcp[:3, 3] - self.points[key]))

    def execute(self, phase, action):
        before = None
        started = self.node.now()
        first_row = len(self.node.rows)
        self.node.duration_scale = 1.5 + .5 * float(action[2])
        shift = np.array([.001 * action[0], .001 * action[1], 0.0])
        failed, error, bonus = False, '', 0.0
        print('STEP:', PHASES[phase], 'action=', action, flush=True)
        try:
            before = self.distance_to(phase)
            if phase == 0:
                self.points = waypoints(self.pick_observed + shift, self.case['goal_center'])
                move_line(self.node, self.sim, self.joints, self.points['above_pick'], 'above_pick')
                move_line(self.node, self.sim, self.joints, self.points['pick'], 'descend')
            elif phase == 1:
                self.node.dwell(.2 * self.node.duration_scale)
                self.sim.attach()
                tcp, box = self.sim.scene()
                held_pose = np.linalg.inv(tcp) @ box

                def held_guard():
                    self.base_guard()
                    t, b = self.sim.scene()
                    e = pose_error(held_pose, np.linalg.inv(t) @ b)
                    if (self.sim.state != 'attached' or np.linalg.norm(e[:3]) > .005
                            or np.linalg.norm(e[3:]) > np.deg2rad(3)):
                        raise RuntimeError('Vật không còn được giữ đúng tư thế')

                self.node.guard = held_guard
                bonus = 2.0
            elif phase == 2:
                move_line(self.node, self.sim, self.joints, self.points['lift'], 'lift')
                self.node.dwell(.3)
                height = self.sim.scene()[1][2, 3] - self.true_initial_z
                if height < .10:
                    raise RuntimeError('Vật chưa nâng đủ 10 cm')
                bonus = 3.0
            elif phase == 3:
                move_line(self.node, self.sim, self.joints, self.points['above_goal'] + shift, 'transfer')
            elif phase == 4:
                move_line(self.node, self.sim, self.joints, self.points['place'] + shift, 'lower')
                self.node.dwell(.2)
                self.node.guard = self.base_guard
                self.sim.detach()
                settle(self.node, self.sim, np.array(self.case['goal_center']))
            elif phase == 5:
                move_line(self.node, self.sim, self.joints, self.points['retreat'], 'retreat')
                self.final = settle(self.node, self.sim, np.array(self.case['goal_center']))
                if self.sim.state != 'detached':
                    raise RuntimeError('Chưa nhả vật')
                bonus = 20.0
            else:
                raise ValueError('Pha không hợp lệ')
            sample = self.observe()
            after = self.distance_to(phase)
        except (RuntimeError, ValueError) as exc:
            failed, error, bonus = True, str(exc), 0.0
            # Không trả observation truth hoặc toàn 0 khi lỗi.
            if self.latest is None:
                raise
            sample, after = self.latest, before
            try:
                pause_sim()
            except RuntimeError:
                self.close()
                raise
        jerk, limit = trace_cost(self.node.rows[first_row:], self.node.lower, self.node.upper)
        return {'sample': sample, 'before': before, 'after': after,
                'seconds': float(max(0, self.node.now() - started)),
                'jerk_cost': jerk, 'limit_cost': limit, 'bonus': bonus,
                'failed': failed, 'error': error, 'phase': PHASES[phase],
                'duration_scale': self.node.duration_scale,
                'observation_age_s': float(sample['age']),
                'run_dir': str(self.run)}

    def record(self, action, reward, terms, info):
        # Sau mỗi pha, ghi thêm một dòng vào steps.jsonl.
        record = dict(info, action=action.tolist(), reward=reward)
        with (self.run / "steps.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps(record, ensure_ascii=False) + "\n")

        # Nếu robot còn pha tiếp theo, quay lại mô phỏng ngay.
        if not (info["failed"] or info["is_success"]):
            return

        # Lượt đã kết thúc: lưu dữ liệu khớp và dữ liệu vật.
        self.node.save()
        self.sim.save()

        result = dict(
            record,
            final=getattr(self, "final", None),
            status="success" if info["is_success"] else "failed",
        )
        (self.run / "summary.json").write_text(
            json.dumps(result, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )

    def close(self):
        # Chỉ dừng process group do backend này tạo, không pkill mọi Gazebo.
        if self.process is not None:
            try:
                os.killpg(self.process.pid, signal.SIGINT)
                self.process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=5)
            except ProcessLookupError:
                pass
            self.process = None
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        self.sim = None
        if self.owns_ros:
            if rclpy.ok():
                rclpy.shutdown()
            self.owns_ros = False
        if self.launch_log is not None:
            self.launch_log.close()
            self.launch_log = None
        self.sensor = self.latest = None
