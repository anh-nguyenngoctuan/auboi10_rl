from collections import deque
import csv
import json
import os
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from aubo_course.kinematics import (
    JOINT_NAMES,
    read_joints,
    fk,
    pose_error,
)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def frame_leaf(name):
    return name.replace("::", "/").strip("/").split("/")[-1]


def matrix_of(transform):
    t = transform.translation
    r = transform.rotation

    matrix = np.eye(4)

    matrix[:3, :3] = Rotation.from_quat(
        [r.x, r.y, r.z, r.w]
    ).as_matrix()

    matrix[:3, 3] = [t.x, t.y, t.z]

    return matrix


class Checker(Node):
    def __init__(self, metadata):
        super().__init__("fk_checker")

        self.joints = read_joints(metadata["source_urdf"])
        self.length = metadata["tcp_length"]
        self.home = np.array(metadata["home_q"])

        self.states = deque(maxlen=300)
        self.rows = []
        self.last_stamp = -1.0
        self.status = "Waiting for joint states and Gazebo poses"

        self.create_subscription(
            JointState,
            "/joint_states",
            self.on_state,
            qos_profile_sensor_data,
        )

        self.create_subscription(
            TFMessage,
            "/sim/link_poses",
            self.on_pose,
            qos_profile_sensor_data,
        )

    def on_state(self, msg):
        indexes = {
            name: i for i, name in enumerate(msg.name)
        }

        if not all(name in indexes for name in JOINT_NAMES):
            return

        if (
            len(msg.position) != len(msg.name)
            or len(msg.velocity) != len(msg.name)
        ):
            self.status = "Missing position or velocity"
            return

        ids = [indexes[name] for name in JOINT_NAMES]

        q = np.array(msg.position)[ids]
        velocity = np.array(msg.velocity)[ids]

        if (
            np.isfinite(q).all()
            and np.isfinite(velocity).all()
        ):
            self.states.append((
                stamp_seconds(msg.header.stamp),
                q,
                velocity,
                time.monotonic(),
            ))

    def on_pose(self, msg):
        transforms = {
            frame_leaf(t.child_frame_id): t
            for t in msg.transforms
        }

        if (
            "base_link" not in transforms
            or "tcp_link" not in transforms
        ):
            self.status = "Missing base_link or tcp_link"
            return

        base = transforms["base_link"]
        tcp = transforms["tcp_link"]

        if base.header.frame_id != tcp.header.frame_id:
            self.status = "Different parent frames"
            return

        stamp = stamp_seconds(tcp.header.stamp)

        if stamp <= self.last_stamp or not self.states:
            return

        if abs(stamp - stamp_seconds(base.header.stamp)) > 0.001:
            return

        state = min(
            self.states,
            key=lambda item: abs(item[0] - stamp),
        )

        if (
            abs(state[0] - stamp) > 0.03
            or time.monotonic() - state[3] > 1.0
        ):
            self.status = "State and pose timestamps do not match"
            return

        q = state[1]
        velocity = state[2]

        if np.max(np.abs(velocity)) > 0.01:
            self.status = "Waiting for the robot to settle"
            return

        measured = (
            np.linalg.inv(matrix_of(base.transform))
            @ matrix_of(tcp.transform)
        )

        predicted = fk(q, self.joints, self.length)

        error = pose_error(measured, predicted)

        self.rows.append([
            stamp,
            np.linalg.norm(error[:3]),
            np.rad2deg(np.linalg.norm(error[3:])),
            np.max(np.abs(q - self.home)),
        ])

        self.last_stamp = stamp
        self.status = f"Collected {len(self.rows)} samples"


def main():
    project = Path(
        os.environ.get(
            "AUBO_PROJECT_DIR",
            Path.cwd(),
        )
    )

    assets = Path(
        os.environ.get(
            "AUBO_ASSET_DIR",
            (Path.cwd() / ".runtime/source"),
        )
    )

    output = Path(
        os.environ.get("AUBO_RUN_DIR", project / "runs")
    ) / "kinematics_checks"

    output.mkdir(parents=True, exist_ok=True)

    metadata = json.loads(
        (assets / "robot_metadata.json").read_text()
    )

    rclpy.init()
    node = Checker(metadata)

    deadline = time.monotonic() + 45.0

    try:
        while (
            rclpy.ok()
            and time.monotonic() < deadline
            and len(node.rows) < 20
        ):
            rclpy.spin_once(node, timeout_sec=0.1)

        with (output / "fk_check.csv").open(
            "w",
            newline="",
        ) as file:
            writer = csv.writer(file)

            writer.writerow([
                "sim_time",
                "position_error_m",
                "orientation_error_deg",
                "home_error_rad",
            ])

            writer.writerows(node.rows)

        if len(node.rows) < 20:
            raise SystemExit("CHUA DAT: " + node.status)

        values = np.array(node.rows)

        result = {
            "samples": len(node.rows),
            "max_position_error_m": float(values[:, 1].max()),
            "max_orientation_error_deg": float(values[:, 2].max()),
            "max_home_error_rad": float(values[:, 3].max()),
        }

        result["passed"] = (
            result["max_position_error_m"] < 0.002
            and result["max_orientation_error_deg"] < 0.5
            and result["max_home_error_rad"] < 0.02
        )

        (output / "fk_check_summary.json").write_text(
            json.dumps(result, indent=2),
            encoding="utf-8",
        )

        print(json.dumps(result, indent=2))

        if not result["passed"]:
            raise SystemExit(
                "CHUA DAT: check frames, TCP, home and collisions"
            )

        print("PASS: FK agrees with Gazebo at the checked pose.")

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()