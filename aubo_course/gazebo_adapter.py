"""Chỉ tiến trình này biết topic riêng của Gazebo."""
import json
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String

from aubo_course.kinematics import JOINT_NAMES
from aubo_course.sim_io import SimIO


def message(matrix, stamp):
    msg = PoseStamped()
    msg.header.frame_id = "base_link"
    ns = int(round(stamp * 1e9))
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
    p, q = msg.pose.position, msg.pose.orientation
    p.x, p.y, p.z = map(float, matrix[:3, 3])
    q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(matrix[:3, :3]).as_quat())
    return msg


class Adapter(Node):
    def __init__(self):
        super().__init__("gazebo_adapter")
        case = json.loads((Path(os.environ["AUBO_ASSET_DIR"]) / "case.json").read_text())
        self.goal = np.eye(4)
        self.goal[:3, 3] = case["goal_center"]
        self.test = self.declare_parameter("fault_test", "none").value
        self.io = SimIO(self)
        self.joint_sample = None
        self.create_subscription(JointState, "/joint_states", self.joints, qos_profile_sensor_data)
        self.box = self.create_publisher(PoseStamped, "/perception/object_pose", 1)
        self.tcp = self.create_publisher(PoseStamped, "/perception/tcp_pose", 1)
        self.target = self.create_publisher(PoseStamped, "/task/goal_pose", 1)
        self.attached = self.create_publisher(Bool, "/gripper/attached", 10)
        self.error = self.create_publisher(String, "/gripper/error", 10)
        self.create_subscription(Bool, "/gripper/command", self.grip, 10)
        self.last_count = 0
        self.create_timer(0.04, self.publish_scene)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def joints(self, msg):
        self.joint_sample = None
        index = {name: i for i, name in enumerate(msg.name)}
        if len(index) != len(msg.name) or len(msg.velocity) != len(msg.name):
            return
        if all(name in index for name in JOINT_NAMES):
            speed = np.array([msg.velocity[index[name]] for name in JOINT_NAMES])
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.joint_sample = speed, stamp, time.monotonic()

    def grip(self, msg):
        if not msg.data:
            self.io.detach_pub.publish(Empty())
            return
        if self.test == "timeout":
            return
        try:
            tcp, box = self.io.scene()
            if self.joint_sample is None:
                raise ValueError("Thiếu trạng thái khớp")
            v, stamp, wall = self.joint_sample
            if not -0.05 <= self.now() - stamp <= 0.25 or time.monotonic() - wall > 1:
                raise ValueError("Vận tốc khớp cũ")
            n = box[:3, 2]
            d = tcp[:3, 3] - (box[:3, 3] + 0.020 * n)
            gap = float(d @ n)
            lateral = np.linalg.norm(d - gap * n)
            if not (0.0015 <= gap <= 0.0045 and lateral < 0.003
                    and -tcp[:3, 2] @ n >= np.cos(np.deg2rad(5))
                    and np.max(np.abs(v)) < 0.01):
                raise ValueError(f"Từ chối gắn: gap={gap*1000:.2f} mm, lateral={lateral*1000:.2f} mm")
            self.io.attach_pub.publish(Empty())
        except (RuntimeError, ValueError) as exc:
            self.error.publish(String(data=str(exc)))

    def publish_scene(self):
        if self.io.state_count != self.last_count:
            self.attached.publish(Bool(data=self.io.state == "attached"))
            self.last_count = self.io.state_count
        try:
            tcp, box = self.io.scene()
            base, base_t, _ = self.io.world_pose("base_link")
            _, box_t, _ = self.io.world_pose("task_box")
            _, tcp_t, _ = self.io.world_pose("tcp_link")
        except (RuntimeError, ValueError):
            return  # Giữ nguyên dấu thời gian cuối, bên nhận sẽ phát hiện mất mẫu.
        if not np.allclose(base, np.eye(4), atol=1e-5):
            self.error.publish(String(data="Cảnh yêu cầu base_link trùng world"))
            return
        box_stamp = min(base_t, box_t)
        if self.test == "stale_pose":
            box_stamp = max(0.0, box_stamp - 1.0)
        obj = message(box, box_stamp)
        if self.test == "nan_pose":
            obj.pose.position.x = float("nan")
        if self.test != "missing_pose":
            self.box.publish(obj)
        self.tcp.publish(message(tcp, min(base_t, tcp_t)))
        target = message(self.goal, self.now())
        if self.test == "outside_goal":
            target.pose.position.x = 10.0
        self.target.publish(target)


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()