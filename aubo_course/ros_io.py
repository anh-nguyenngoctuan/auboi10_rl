#giao tiếp giữa hệ thống ros2 và python
import csv
import json
import os
import re
import subprocess
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from aubo_course.kinematics import JOINT_NAMES, read_joint_limits
from aubo_course.planner import plan, quintic


def pause_sim():
    """Yêu cầu Gazebo pause; đây không phải E-stop trên robot thật."""
    try:
        result = subprocess.run(
            [
                "gz", "service", "-s", "/world/aubo_lab/control",
                "--reqtype", "gz.msgs.WorldControl",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "2000", "--req", "pause: true",
            ],
            capture_output=True,
            text=True,
            timeout=4.0,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(
            "Không gửi được pause; hãy nhấn Pause hoặc đóng Gazebo"
        ) from exc

    if result.returncode != 0 or not re.search(r"data:\s*true", result.stdout):
        raise RuntimeError(
            "Chưa nhận xác nhận pause; hãy nhấn Pause hoặc đóng Gazebo"
        )


class RobotIO(Node):
    SUPPORTS_DURATION_SCALE = True
    """Gửi quỹ đạo, đọc sáu khớp, kiểm tra phản hồi và ghi CSV."""

    # Giá trị học tập trong mô phỏng, không phải giới hạn do hãng công bố.
    STOP_SPEED = 0.01          # rad/s; dùng cả trước và cuối mỗi đoạn
    GOAL_TOLERANCE = 0.005    # rad
    TRACKING_TOLERANCE = 0.12 # rad
    STABLE_SECONDS = 0.3     # giây mô phỏng
    SETTLE_TIMEOUT = 5.0     # chờ thêm sau thời lượng quỹ đạo

    def __init__(self, *, require_sim_time=True):
        super().__init__("robot_io")

        if require_sim_time and not self.get_parameter("use_sim_time").value:
            raise RuntimeError("Chạy với --ros-args -p use_sim_time:=true")

        assets = Path(os.environ.get(
            "AUBO_ASSET_DIR", str((Path.cwd() / ".runtime/source"))
        )).expanduser()
        self.meta = json.loads(
            (assets / "robot_metadata.json").read_text(encoding="utf-8")
        )
        self.lower, self.upper = read_joint_limits(self.meta["source_urdf"])

        self.q = None
        self.v = None
        self.stamp = -1.0
        self.received = 0.0
        self.fault = None
        self.drop_after = float("inf")
        self.guard = None
        self.path_check = None
        self.rows = []

        project = Path(os.environ.get(
            "AUBO_PROJECT_DIR", str(Path.cwd())
        )).expanduser()
        run_name = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.output = project / "runs" / "joint_motion" / run_name
        self.output.mkdir(parents=True, exist_ok=False)

        self.publisher = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 10
        )
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.on_state,
            qos_profile_sensor_data,
        )

    def now(self):
        """Thời gian từ đồng hồ ROS của node, đơn vị giây."""
        return self.get_clock().now().nanoseconds * 1e-9

    def pump(self):
        """Cho ROS xử lý callback để cập nhật dữ liệu mới."""
        if not rclpy.ok():
            raise RuntimeError("ROS đã dừng")
        rclpy.spin_once(self, timeout_sec=0.02)

    def on_state(self, msg):
        """Đọc JointState, sắp lại các khớp theo JOINT_NAMES."""
        if time.monotonic() >= self.drop_after:
            return

        indexes = {name: i for i, name in enumerate(msg.name)}
        if not all(name in indexes for name in JOINT_NAMES):
            return
        if len(indexes) != len(msg.name):
            self.fault = "JointState có tên khớp bị trùng"
            return
        if (len(msg.position) != len(msg.name)
                or len(msg.velocity) != len(msg.name)):
            self.fault = "JointState thiếu position hoặc velocity"
            return

        ids = [indexes[name] for name in JOINT_NAMES]
        q = np.asarray(msg.position, dtype=float)[ids]
        v = np.asarray(msg.velocity, dtype=float)[ids]
        if not np.isfinite(q).all() or not np.isfinite(v).all():
            self.fault = "JointState có NaN/Inf"
            return

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp < self.stamp:
            self.fault = "Thời gian lùi: hãy khởi động lại bài thử sau reset"
            return
        if stamp > self.stamp:
            self.stamp = stamp
            self.q = q
            self.v = v
            self.received = time.monotonic()

    def check(self):
        """Kiểm tra dữ liệu trước khi cho chương trình tiếp tục."""
        if self.fault:
            raise RuntimeError(self.fault)
        if self.q is None or self.v is None:
            raise RuntimeError("Chưa có JointState đầy đủ")
        if (np.any(self.q < self.lower - 0.001)
                or np.any(self.q > self.upper + 0.001)):
            raise RuntimeError("Phản hồi khớp vượt giới hạn")

        age = self.now() - self.stamp
        wall_age = time.monotonic() - self.received
        if wall_age > 1.0 or not -0.05 <= age <= 0.25:
            raise RuntimeError(
                "WATCHDOG: phản hồi khớp cũ hoặc mất; "
                f"tuổi theo ROS={age:.3f}s; theo máy tính={wall_age:.3f}s"
            )
        if self.guard is not None:
            self.guard()

    def ready(self):
        """Chờ đồng hồ, phản hồi và kết nối tới controller."""
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            self.pump()
            if (self.q is not None and self.now() > 0
                    and self.publisher.get_subscription_count() > 0):
                self.check()
                self.dwell(0.3)
                if np.max(np.abs(self.v)) <= self.STOP_SPEED:
                    return
        raise RuntimeError(
            "Chưa sẵn sàng: kiểm controller, /clock và /joint_states"
        )

    def dwell(self, seconds):
        """Chờ theo thời gian mô phỏng nhưng vẫn xử lý và kiểm tra ROS."""
        seconds = float(seconds)
        if not np.isfinite(seconds) or seconds < 0:
            raise ValueError("Thời gian chờ phải hữu hạn và không âm")
        finish = self.now() + seconds
        deadline = time.monotonic() + max(10.0, 6 * seconds)
        while self.now() < finish:
            self.pump()
            self.check()
            if time.monotonic() > deadline:
                raise RuntimeError("Hết thời gian chờ mô phỏng")

    def move(self, goal, label):
        """Gửi một đoạn; chỉ trả về khi đo được robot đã tới và ổn định."""
        goal = np.asarray(goal, dtype=float)
        if goal.shape != (6,) or not np.isfinite(goal).all():
            raise ValueError("goal phải gồm đúng 6 góc hữu hạn, đơn vị rad")

        self.pump()
        self.check()
        if np.max(np.abs(self.v)) > self.STOP_SPEED:
            raise RuntimeError("Chỉ lập đoạn mới khi robot đứng yên")
        if self.publisher.get_subscription_count() == 0:
            raise RuntimeError("Chưa có controller nhận topic quỹ đạo")

        # 1. Lập quỹ đạo từ góc đo hiện tại đến góc đích.
        q0 = self.q.copy()
        times, positions, velocities, accelerations, _ = plan(
            q0, goal, self.lower, self.upper
        )
        scale = float(getattr(self, 'duration_scale', 1.0))
        if not np.isfinite(scale) or not 1.0 <= scale <= 2.0:
            raise ValueError('duration_scale phải nằm trong [1,2]')
        if scale != 1.0:
            duration = float(times[-1]) * scale
            times = np.linspace(0.0, duration, int(np.ceil(duration / .05)) + 1)
            positions, velocities, accelerations, _ = quintic(q0, goal, duration, times)
        if self.path_check is not None:
            self.path_check(positions)
        # Kiểm tra lại phản hồi sau công đoạn tính toán đường đi.
        self.pump()
        self.check()

        # 2. Đóng gói và gửi toàn bộ quỹ đạo MỘT lần.
        message = JointTrajectory()
        message.joint_names = list(JOINT_NAMES)
        start_ns = self.get_clock().now().nanoseconds + 300_000_000
        sec, nanosec = divmod(start_ns, 1_000_000_000)
        message.header.stamp.sec = int(sec)
        message.header.stamp.nanosec = int(nanosec)

        for t, q, v, a in zip(times, positions, velocities, accelerations):
            point = JointTrajectoryPoint()
            point.positions = q.tolist()
            point.velocities = v.tolist()
            point.accelerations = a.tolist()
            ns = int(round(float(t) * 1e9))
            sec, nanosec = divmod(ns, 1_000_000_000)
            point.time_from_start.sec = int(sec)
            point.time_from_start.nanosec = int(nanosec)
            message.points.append(point)
        self.publisher.publish(message)

        # 3. Khởi tạo các biến TRƯỚC vòng lặp, trong cùng hàm move().
        start = start_ns * 1e-9
        T = float(times[-1])
        wall_started = time.monotonic()
        wall_limit = max(30.0, 6 * T + 10.0)
        deadline = wall_started + wall_limit
        stable_since = None
        last_logged = -1.0

        # 4. Theo dõi chuyển động: mọi dòng kiểm tra nằm TRONG while.
        while True:
            self.pump()
            self.check()
            elapsed = self.stamp - start
            q_ref, v_ref, a_ref, j_ref = quintic(q0, goal, T, [elapsed])
            if elapsed < 0 or elapsed > T:
                v_ref[:] = 0.0
                a_ref[:] = 0.0
                j_ref[:] = 0.0

            if self.stamp > last_logged:
                self.rows.append([
                    label, self.stamp, elapsed,
                    *q_ref[0], *self.q, *v_ref[0], *self.v,
                    *a_ref[0], *j_ref[0],
                ])
                last_logged = self.stamp

            tracking_error = float(np.max(np.abs(self.q - q_ref[0])))
            if tracking_error > self.TRACKING_TOLERANCE:
                raise RuntimeError(
                    f"[{label}] Sai lệch bám quỹ đạo quá lớn: "
                    f"{tracking_error:.6f} rad"
                )

            errors = np.abs(self.q - goal)
            position_error = float(np.max(errors))
            speed = float(np.max(np.abs(self.v)))
            arrived = (
                elapsed >= T
                and position_error < self.GOAL_TOLERANCE
                and speed <= self.STOP_SPEED
            )
            if arrived:
                if stable_since is None:
                    stable_since = self.stamp
                if self.stamp - stable_since >= self.STABLE_SECONDS:
                    print(f"PASS: {label}", flush=True)
                    return
            else:
                stable_since = None

            # Tính biến rồi mới dùng: không đặt khối này ngoài hàm/while.
            sim_elapsed = self.now() - start
            wall_now = time.monotonic()
            sim_expired = sim_elapsed > T + self.SETTLE_TIMEOUT
            wall_expired = wall_now > deadline
            if sim_expired or wall_expired:
                reason = (
                    "quá thời gian mô phỏng"
                    if sim_expired else "quá thời gian máy tính"
                )
                worst_joint = JOINT_NAMES[int(np.argmax(errors))]
                raise RuntimeError(
                    f"[{label}] Chưa tới đích ổn định: {reason}; "
                    f"T={T:.2f}s; sim_elapsed={sim_elapsed:.2f}s; "
                    f"wall_elapsed={wall_now - wall_started:.2f}s "
                    f"(giới hạn {wall_limit:.2f}s); "
                    f"sai số góc lớn nhất={position_error:.6f} rad "
                    f"tại {worst_joint} (cần < {self.GOAL_TOLERANCE}); "
                    f"vận tốc lớn nhất={speed:.6f} rad/s "
                    f"(cần <= {self.STOP_SPEED}); "
                    f"cần ổn định liên tục {self.STABLE_SECONDS}s"
                )

    def save(self):
        """Lưu đúng các cột mà plot_joint_motion.py đang đọc."""
        columns = ["segment", "sim_time", "elapsed"]
        for prefix in ["q_ref", "q", "v_ref", "v", "a_ref", "j_ref"]:
            columns.extend(f"{prefix}_{i}" for i in range(6))
        self.output.mkdir(parents=True, exist_ok=True)
        with (self.output / "joints.csv").open(
            "w", newline="", encoding="utf-8"
        ) as stream:
            writer = csv.writer(stream)
            writer.writerow(columns)
            writer.writerows(self.rows)
        print("Log:", self.output, flush=True)
