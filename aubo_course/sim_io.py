"""Đọc pose Gazebo và điều khiển cơ cấu gắp lý tưởng."""

import csv
import time

import numpy as np
from scipy.spatial.transform import Rotation

from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String
from tf2_msgs.msg import TFMessage


def leaf(name):
    """Lấy phần tên cuối của một frame."""
    return (
        name.replace("::", "/")
        .strip("/")
        .split("/")[-1]
    )


def matrix_of(transform):
    """Chuyển phép biến đổi trong message thành ma trận 4x4."""
    p = transform.translation
    r = transform.rotation

    values = [
        p.x, p.y, p.z,
        r.x, r.y, r.z, r.w,
    ]

    if not np.isfinite(values).all():
        raise RuntimeError("Pose Gazebo có NaN/Inf")

    T = np.eye(4)

    T[:3, :3] = Rotation.from_quat(
        [r.x, r.y, r.z, r.w]
    ).as_matrix()

    T[:3, 3] = [p.x, p.y, p.z]

    return T


class SimIO:
    def __init__(self, node):
        # Dùng lại đối tượng RobotIO, không tạo node ROS mới.
        self.node = node

        # Bộ nhớ chứa các phép biến đổi nhận từ Gazebo.
        self.frames = {}

        # Trạng thái gắn/nhả nhận từ plugin.
        self.state = None
        self.state_count = 0

        # Các dòng dữ liệu sẽ lưu vào CSV.
        self.rows = []

        # Kênh gửi yêu cầu gắn và nhả.
        self.attach_pub = node.create_publisher(
            Empty,
            "/gripper/attach",
            10,
        )

        self.detach_pub = node.create_publisher(
            Empty,
            "/gripper/detach",
            10,
        )

        # Kênh nhận trạng thái gắn/nhả.
        node.create_subscription(
            String,
            "/gripper/state",
            self.on_state,
            10,
        )

        # Kênh nhận pose robot và hộp.
        for topic in [
            "/sim/link_poses",
            "/sim/box_poses",
        ]:
            node.create_subscription(
                TFMessage,
                topic,
                self.on_pose,
                qos_profile_sensor_data,
            )

    def on_state(self, msg):
        """Nhận trạng thái mới từ plugin."""
        if msg.data in ("attached", "detached"):
            self.state = msg.data
            self.state_count += 1

    def on_pose(self, msg):
        """Lưu các pose mới nhận được."""
        for item in msg.transforms:
            child = leaf(item.child_frame_id)
            parent = leaf(item.header.frame_id)

            stamp = (
                item.header.stamp.sec
                + item.header.stamp.nanosec * 1e-9
            )

            self.frames[child] = (
                parent,
                matrix_of(item.transform),
                stamp,
                time.monotonic(),
            )

            # Ghi pose hộp khi pose đó được biểu diễn theo world.
            if (
                child == "task_box"
                and parent in ("aubo_lab", "world", "")
            ):
                p = item.transform.translation

                self.rows.append([
                    stamp,
                    p.x,
                    p.y,
                    p.z,
                    self.state or "unknown",
                ])

    def world_pose(self, child):
        """Ghép các phép biến đổi để tìm pose theo world."""
        T = np.eye(4)
        stamps = []

        for _ in range(10):
            if child in ("aubo_lab", "world", ""):
                if not stamps:
                    raise RuntimeError(
                        "Không có pose cần đo"
                    )

                return T, min(stamps), max(stamps)

            if child not in self.frames:
                raise RuntimeError(
                    "Thiếu frame: " + child
                )

            (
                parent,
                relative,
                stamp,
                received,
            ) = self.frames[child]

            age = self.node.now() - stamp

            if (
                time.monotonic() - received > 1.0
                or not -0.05 <= age <= 0.25
            ):
                raise RuntimeError(
                    "Pose cũ: " + child
                )

            T = relative @ T
            stamps.append(stamp)

            child = parent

        raise RuntimeError(
            "Frame có vòng lặp hoặc chuỗi quá dài"
        )

    def scene(self):
        """Trả về pose TCP và hộp theo base_link."""
        base, b0, b1 = self.world_pose("base_link")
        tcp, t0, t1 = self.world_pose("tcp_link")
        box, o0, o1 = self.world_pose("task_box")

        if (
            max(b1, t1, o1) - min(b0, t0, o0)
            > 0.08
        ):
            raise RuntimeError(
                "Pose lệch thời gian quá 80 ms"
            )

        inverse_base = np.linalg.inv(base)

        return (
            inverse_base @ tcp,
            inverse_base @ box,
        )

    def ready(self):
        """Chờ pose và kênh điều khiển sẵn sàng."""
        deadline = time.monotonic() + 20.0
        last_error = "Chưa có pose"

        while time.monotonic() < deadline:
            self.node.pump()

            try:
                self.scene()
            except RuntimeError as exc:
                last_error = str(exc)
                continue

            if (
                self.detach_pub.get_subscription_count()
                > 0
            ):
                # Cho RobotIO kiểm tra thêm pose khi giám sát.
                self.node.guard = self.scene
                return

        raise RuntimeError(
            last_error
            + "; kiểm PosePublisher và bridge"
        )

    def request(self, wanted):
        """Gửi yêu cầu và chờ xác nhận trạng thái mới."""
        publisher = (
            self.attach_pub
            if wanted == "attached"
            else self.detach_pub
        )

        count_before = self.state_count
        deadline = time.monotonic() + 6.0
        next_send = 0.0

        while time.monotonic() < deadline:
            self.node.pump()
            self.node.check()

            if (
                publisher.get_subscription_count() > 0
                and time.monotonic() >= next_send
            ):
                publisher.publish(Empty())
                next_send = time.monotonic() + 0.5

            if (
                self.state_count > count_before
                and self.state == wanted
            ):
                print("Gripper:", wanted)
                return

        raise RuntimeError(
            "Không nhận xác nhận "
            + wanted
            + ". Khởi động lại Gazebo cho một lượt thử mới."
        )

    def can_attach(self, side=0.04):
        """Kiểm tra TCP có đủ gần và đúng hướng để gắn hộp."""
        tcp, box = self.scene()

        # Trục z của hộp: pháp tuyến hướng ra mặt trên.
        normal = box[:3, 2]

        # Tâm mặt trên của hộp.
        top_center = (
            box[:3, 3]
            + (side / 2) * normal
        )

        # Vector từ tâm mặt trên hộp tới TCP.
        delta = tcp[:3, 3] - top_center

        # Khe hở theo phương pháp tuyến.
        gap = float(delta @ normal)

        # Độ lệch ngang so với tâm mặt trên.
        lateral = np.linalg.norm(
            delta - gap * normal
        )

        # Trục z của TCP phải hướng về phía mặt hộp.
        aligned = (
            float((-tcp[:3, 2]) @ normal)
            >= np.cos(np.deg2rad(5))
        )

        # Các khớp phải gần đứng yên.
        stopped = (
            np.max(np.abs(self.node.v)) < 0.01
        )
        print(
            f"GRASP | gap={1000 * gap:.2f} mm | "
            f"lateral={1000 * lateral:.2f} mm | "
            f"aligned={aligned} | stopped={stopped} | "
            f"vmax={np.max(np.abs(self.node.v)):.4f} rad/s",
            flush=True,
        )
        return bool(
            0.0015 <= gap <= 0.0045
            and lateral < 0.003
            and aligned
            and stopped
        )

    def attach(self):
        """Chỉ gửi lệnh gắn nếu điều kiện hình học đạt."""
        if not self.can_attach():
            raise ValueError(
                "Từ chối gắn: TCP chưa đúng "
                "khoảng cách/hướng hoặc còn chuyển động"
            )

        self.request("attached")

    def detach(self):
        """Gửi lệnh nhả và chờ xác nhận."""
        self.request("detached")

    def save(self):
        """Lưu dữ liệu hộp vào object.csv."""
        path = self.node.output / "object.csv"

        with path.open("w", newline="") as stream:
            writer = csv.writer(stream)

            writer.writerow([
                "sim_time",
                "x_world",
                "y_world",
                "z_world",
                "gripper_state",
            ])

            writer.writerows(self.rows)