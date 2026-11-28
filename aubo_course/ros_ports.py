"""Giao diện mà task.move_line và task.settle dùng ở phía policy."""
import time
from bisect import bisect_left
from collections import deque
from operator import attrgetter
from typing import NamedTuple

import numpy as np
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, String


class TimedSample(NamedTuple):
    ns: int
    wall: float
    value: object


def match_samples(streams, now_ns, wall):
    """Ghép bộ mới nhất còn tươi. Với cùng mốc chung, chọn bộ lệch ít nhất."""
    streams = [[s for s in stream if -50_000_000 <= now_ns - s.ns <= 250_000_000
                and wall - s.wall <= 1.0] for stream in streams]
    if not all(streams):
        return None
    frontier = min(stream[-1].ns for stream in streams)
    anchors = {s.ns for stream in streams for s in stream if s.ns <= frontier}
    for anchor in sorted(anchors, reverse=True):
        # Mỗi luồng có ít nhất một mẫu tại hoặc sau anchor.
        group = [stream[bisect_left(stream, anchor, key=attrgetter("ns"))]
                 for stream in streams]
        if max(s.ns for s in group) - anchor <= 80_000_000:
            return group
    return None


class Ports:
    def __init__(self, node):
        self.node = node
        self.frames = {}
        self.pose_history = {"tcp_link": deque(maxlen=16), "task_box": deque(maxlen=16)}
        self.state = None
        self.acks = 0
        self.command = node.create_publisher(Bool, "/gripper/command", 10)
        node.create_subscription(Bool, "/gripper/attached", self.on_state, 10)
        node.create_subscription(String, "/gripper/error", self.on_error, 10)
        for key, topic in (("task_box", "/perception/object_pose"),
                           ("tcp_link", "/perception/tcp_pose"), ("goal", "/task/goal_pose")):
            node.create_subscription(PoseStamped, topic,
                lambda msg, k=key: self.on_pose(k, msg), 1)

    def on_error(self, msg):
        self.node.fault = msg.data

    def on_state(self, msg):
        self.state = "attached" if msg.data else "detached"
        self.acks += 1

    def on_pose(self, key, msg):
        p, q = msg.pose.position, msg.pose.orientation
        xyz = [p.x, p.y, p.z]
        quat = [q.x, q.y, q.z, q.w]
        if (msg.header.frame_id != "base_link" or not np.isfinite(xyz + quat).all()
                or abs(np.linalg.norm(quat) - 1) > 0.01):
            self.node.fault = f"{key}: sai frame hoặc pose/quaternion không hợp lệ"
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if key in self.frames:
            previous = self.frames[key][1]
            if stamp < previous:
                self.node.fault = f"{key}: thời gian lùi"
                return
            if stamp == previous:
                return
        T = np.eye(4)
        T[:3, :3] = Rotation.from_quat(quat).as_matrix()
        T[:3, 3] = xyz
        wall = time.monotonic()
        self.frames[key] = T, stamp, wall
        if key in self.pose_history:
            ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self.pose_history[key].append(TimedSample(ns, wall, T))

    def world_pose(self, key):
        if key not in self.frames:
            raise RuntimeError("Đang chờ pose " + key)
        T, stamp, wall = self.frames[key]
        if not -0.05 <= self.node.now() - stamp <= 0.25 or time.monotonic() - wall > 1.0:
            raise RuntimeError("Pose cũ: " + key)
        return T, stamp, stamp  # task.settle dùng pose trong base_link.

    def synced_sample(self):
        n = self.node
        startup = getattr(n, "current_phase", "START") == "START"
        deadline = time.monotonic() + 1.0
        while True:
            if n.fault:
                raise RuntimeError(n.fault)
            _, t, _ = self.world_pose("tcp_link")
            _, b, _ = self.world_pose("task_box")
            now = n.now()
            wall = time.monotonic()
            if not -0.05 <= now - n.stamp <= 0.25 or wall - n.received > 1.0:
                raise RuntimeError("WATCHDOG: phản hồi khớp cũ hoặc mất")
            group = match_samples((self.pose_history["tcp_link"], self.pose_history["task_box"],
                                   n.joint_history), round(now * 1e9), wall)
            if group is not None:
                tcp, box, joint = group
                q, v = joint.value
                return tcp.value, box.value, min(s.ns for s in group) / 1e9, q, v
            if not startup or time.monotonic() >= deadline:
                raise RuntimeError(
                    "Không có bộ pose/khớp còn mới lệch ≤ 80 ms. Mẫu mới nhất: "
                    f"TCP={t:.9f} s, hộp={b:.9f} s, khớp={n.stamp:.9f} s; "
                    f"số mẫu khớp đã lưu={len(n.joint_history)}"
                )
            n.pump()

    def scene(self):
        tcp, box, _, _, _ = self.synced_sample()
        return tcp, box

    def grip(self, attached):
        n = self.node
        count = self.acks
        end = time.monotonic() + 6.0
        send_at = 0.0
        want = "attached" if attached else "detached"
        while time.monotonic() < end:
            n.pump()
            n.check()
            if self.acks > count and self.state == want:
                return
            if time.monotonic() >= send_at:
                self.command.publish(Bool(data=attached))
                send_at = time.monotonic() + 0.5
        raise RuntimeError("Timeout chờ gripper xác nhận " + want)