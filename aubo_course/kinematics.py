import xml.etree.ElementTree as ET

import numpy as np


JOINT_NAMES = [
    "shoulder_joint",
    "upperArm_joint",
    "foreArm_joint",
    "wrist1_joint",
    "wrist2_joint",
    "wrist3_joint",
]


def rot(axis, angle):
    c = np.cos(angle)
    s = np.sin(angle)

    if axis == "x":
        return np.array([
            [1, 0, 0],
            [0, c, -s],
            [0, s, c],
        ], dtype=float)

    if axis == "y":
        return np.array([
            [c, 0, s],
            [0, 1, 0],
            [-s, 0, c],
        ], dtype=float)

    if axis == "z":
        return np.array([
            [c, -s, 0],
            [s, c, 0],
            [0, 0, 1],
        ], dtype=float)

    raise ValueError("axis must be x, y or z")


def transform(xyz, rpy):
    roll, pitch, yaw = rpy

    T = np.eye(4)
    T[:3, :3] = (
        rot("z", yaw)
        @ rot("y", pitch)
        @ rot("x", roll)
    )

    T[:3, 3] = xyz

    return T


def read_joints(urdf_path):
    root = ET.parse(urdf_path).getroot()

    joints = []
    expected_parent = "base_link"

    for name in JOINT_NAMES:
        joint = root.find(f"joint[@name='{name}']")

        if joint is None:
            raise ValueError(f"Missing joint: {name}")

        parent = joint.find("parent").get("link")
        child = joint.find("child").get("link")

        if (
            parent != expected_parent
            or joint.get("type") != "revolute"
        ):
            raise ValueError(
                f"Unexpected chain or joint type: {name}"
            )

        origin = joint.find("origin")

        xyz = np.array(
            origin.get("xyz").split(),
            dtype=float,
        )

        rpy = np.array(
            origin.get("rpy").split(),
            dtype=float,
        )

        axis = np.array(
            joint.find("axis").get("xyz").split(),
            dtype=float,
        )

        if not np.allclose(axis, [0, 0, 1]):
            raise ValueError(
                f"This lesson requires local z axis: {name}"
            )

        joints.append({
            "name": name,
            "origin": transform(xyz, rpy),
        })

        expected_parent = child

    if expected_parent != "wrist3_Link":
        raise ValueError("Unexpected end link")

    return joints


def fk(q, joints, tcp_length=0.12):
    q = np.asarray(q, dtype=float)

    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError(
            "q must contain 6 finite angles in radians"
        )

    if len(joints) != 6:
        raise ValueError("Expected 6 joints")

    T = np.eye(4)

    for i, joint in enumerate(joints):
        motion = np.eye(4)

        motion[:3, :3] = rot("z", q[i])

        T = T @ joint["origin"] @ motion

    T_tcp = transform(
        [0, 0, tcp_length],
        [0, 0, 0],
    )

    return T @ T_tcp

from scipy.spatial.transform import Rotation

def read_joint_limits(urdf_path):
    root = ET.parse(urdf_path).getroot()

    lower = []
    upper = []

    for name in JOINT_NAMES:
        joint = root.find(f"joint[@name='{name}']")

        if joint is None:
            raise ValueError(f"Missing joint: {name}")

        limit = joint.find("limit")

        if limit is None:
            raise ValueError(f"Missing limit: {name}")

        lo = float(limit.get("lower", "nan"))
        hi = float(limit.get("upper", "nan"))

        if not np.isfinite([lo, hi]).all() or lo >= hi:
            raise ValueError(f"Invalid limits: {name}")

        lower.append(lo)
        upper.append(hi)

    return np.array(lower), np.array(upper)

def pose_error(T_target, T_current):
    position_error = (
        T_target[:3, 3] - T_current[:3, 3]
    )

    R_error = (
        T_target[:3, :3]
        @ T_current[:3, :3].T
    )

    orientation_error = (
        Rotation.from_matrix(R_error).as_rotvec()
    )

    return np.concatenate([
        position_error,
        orientation_error,
    ])

def jacobian(
    q,
    joints,
    tcp_length=0.12,
    epsilon=1e-6,
):
    # Đảm bảo các góc được lưu bằng số thực.
    q = np.asarray(q, dtype=float)

    # Tính tư thế tại cấu hình gốc để làm mốc so sánh.
    T_current = fk(q, joints, tcp_length)

    # Chuẩn bị ma trận:
    # 6 thành phần thay đổi tư thế × 6 khớp.
    J = np.zeros((6, 6))

    # Thử lần lượt từng khớp.
    for i in range(6):

        # Mỗi lượt đều bắt đầu từ cấu hình gốc.
        q_shifted = q.copy()

        # Chỉ tăng góc của khớp đang xét.
        q_shifted[i] += epsilon

        # Tính tư thế sau khi tăng góc.
        T_shifted = fk(
            q_shifted,
            joints,
            tcp_length,
        )

        # Đo thay đổi tư thế rồi chia cho thay đổi góc.
        # Kết quả là cột Jacobian của khớp i.
        J[:, i] = (
            pose_error(T_shifted, T_current)
            / epsilon
        )

    # Trả về sau khi đã tính đủ sáu cột.
    return J

def ik(
    T_target,
    q_seed,
    joints,
    q_min,
    q_max,
    tcp_length=0.12,
    max_iter=200,
):
    T_target = np.asarray(T_target, dtype=float)

    q = np.asarray(q_seed, dtype=float).copy()

    q_min = np.asarray(q_min, dtype=float)
    q_max = np.asarray(q_max, dtype=float)

    # Kiểm tra ma trận mục tiêu.
    if (
        T_target.shape != (4, 4)
        or not np.isfinite(T_target).all()
    ):
        raise ValueError(
            "Target must be a finite 4x4 matrix"
        )

    R = T_target[:3, :3]

    if (
        not np.allclose(
            T_target[3, :],
            [0, 0, 0, 1],
        )
        or not np.allclose(
            R.T @ R,
            np.eye(3),
            atol=1e-6,
        )
        or not np.isclose(
            np.linalg.det(R),
            1.0,
            atol=1e-6,
        )
    ):
        raise ValueError(
            "Target must be a valid rigid transform"
        )

    # Kiểm tra góc và giới hạn.
    for value in [q, q_min, q_max]:
        if (
            value.shape != (6,)
            or not np.isfinite(value).all()
        ):
            raise ValueError(
                "Angles and limits must be "
                "finite arrays of size 6"
            )

    if np.any(q_min >= q_max):
        raise ValueError(
            "Each lower limit must be "
            "smaller than upper limit"
        )

    if np.any(q < q_min) or np.any(q > q_max):
        raise ValueError(
            "Starting angles are outside joint limits"
        )

    # Các tham số của thuật toán.
    position_tolerance = 1e-4
    orientation_tolerance = np.deg2rad(0.5)

    damping = 0.01
    max_step = 0.15

    weights = np.array([
        1, 1, 1,
        0.2, 0.2, 0.2,
    ])

    for iteration in range(max_iter + 1):
        T_current = fk(q, joints, tcp_length)

        error = pose_error(T_target, T_current)

        position_norm = np.linalg.norm(error[:3])
        orientation_norm = np.linalg.norm(error[3:])

        # Chỉ thành công khi cả hai sai số đều đạt.
        if (
            position_norm < position_tolerance
            and orientation_norm < orientation_tolerance
        ):
            return q

        if iteration == max_iter:
            break

        # Tính lượng sửa góc bằng DLS.
        J = jacobian(q, joints, tcp_length)

        J_weighted = weights[:, None] * J
        error_weighted = weights * error

        A = (
            J_weighted @ J_weighted.T
            + damping**2 * np.eye(6)
        )

        dq = (
            J_weighted.T
            @ np.linalg.solve(A, error_weighted)
        )

        # Giới hạn lượng sửa trong một lượt.
        largest_step = np.max(np.abs(dq))

        if largest_step > max_step:
            dq *= max_step / largest_step

        # Giữ góc mới trong giới hạn của mô hình.
        q = np.clip(q + dq, q_min, q_max)

    raise RuntimeError(
        f"IK did not converge: "
        f"position={position_norm:.6f} m, "
        f"orientation="
        f"{np.rad2deg(orientation_norm):.3f} deg"
    )