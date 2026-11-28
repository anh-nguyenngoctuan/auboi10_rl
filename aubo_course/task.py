import time
import numpy as np
from aubo_course.kinematics import fk, ik, pose_error, transform
from aubo_course.planner import plan


def waypoints(pick, goal, side=0.04):
    """pick/goal là TÂM hộp trong base_link, không phải TCP."""
    pick = np.asarray(pick, dtype=float)
    goal = np.asarray(goal, dtype=float)
    if pick.shape != (3,) or goal.shape != (3,):
        raise ValueError("Cần tọa độ x,y,z của hai tâm hộp")
    if not np.isfinite([*pick, *goal, side]).all() or side <= 0:
        raise ValueError("Tọa độ/kích thước không hợp lệ")
    pick_tip = pick + [0, 0, side / 2 + 0.003]
    # Đáy hộp còn cách bàn 3 mm khi nhả, tránh ép bàn.
    place_tip = goal + [0, 0, side / 2 + 0.003 + 0.003]
    high_z = max(pick_tip[2], place_tip[2]) + 0.14
    return {
        "above_pick": np.array([pick[0], pick[1], high_z]),
        "pick": pick_tip,
        "lift": np.array([pick[0], pick[1], high_z]),
        "above_goal": np.array([goal[0], goal[1], high_z]),
        "place": place_tip,
        "retreat": np.array([goal[0], goal[1], high_z]),
    }


def corridor_error(point, start, end):
    """Khoảng cách từ một điểm tới đoạn thẳng hữu hạn."""
    direction = end - start
    length2 = float(direction @ direction)
    u = 0.0 if length2 < 1e-16 else np.clip(
        ((point - start) @ direction) / length2, 0.0, 1.0)
    nearest = start + u * direction
    return float(np.linalg.norm(point - nearest))


def check_path(positions, start, end, joints, length):
    for q in positions:
        T = fk(q, joints, length)
        if corridor_error(T[:3, 3], start, end) > 0.003:
            raise RuntimeError("Quỹ đạo đặt lệch hành lang TCP hơn 3 mm")
        if -T[2, 2] < np.cos(np.deg2rad(2)):
            raise RuntimeError("Quỹ đạo đặt làm TCP nghiêng quá 2 độ")


def line_goals(q_start, end, joints, lower, upper, length):
    """Chia đường Cartesian thành các đoạn dài không quá 2 cm."""
    q = np.asarray(q_start, dtype=float).copy()
    start = fk(q, joints, length)[:3, 3]
    end = np.asarray(end, dtype=float)
    if end.shape != (3,) or not np.isfinite(end).all():
        raise ValueError("Đích phải là ba tọa độ hữu hạn")
    count = max(1, int(np.ceil(np.linalg.norm(end - start) / 0.02)))
    goals = []
    for fraction in np.linspace(0, 1, count + 1)[1:]:
        point = start + fraction * (end - start)
        target = transform(point, [np.pi, 0, 0])
        solved = ik(target, q, joints, lower, upper, length)
        if np.max(np.abs(solved - q)) > 0.25:
            raise RuntimeError("IK thay đổi góc quá lớn giữa hai waypoint")
        _, positions, _, _, _ = plan(q, solved, lower, upper)
        check_path(positions, start, end, joints, length)
        goals.append(solved)
        q = solved
    return start, goals


def refresh(node, sim):
    """Đọc lại phản hồi sau khi tính IK; không dùng ảnh chụp trạng thái cũ."""
    deadline = time.monotonic() + 4.0
    last_error = "Chưa có dữ liệu mới"
    while time.monotonic() < deadline:
        node.pump()
        try:
            node.check()
            sim.scene()
            return
        except RuntimeError as exc:
            last_error = str(exc)
            if node.fault:
                raise
    raise RuntimeError(last_error)


def settle(node, sim, target, timeout=6.0):
    """Tâm hộp đúng đích và tốc độ sai phân thấp liên tục 0.5 s."""
    deadline = time.monotonic() + max(30.0, 6 * timeout)
    begin = node.now()
    previous = None
    stable_since = None
    while node.now() - begin < timeout and time.monotonic() < deadline:
        node.pump()
        node.check()
        box, stamp, _ = sim.world_pose("task_box")
        p = box[:3, 3].copy()
        if previous is None:
            previous = (stamp, p)
            continue
        old_t, old_p = previous
        if stamp <= old_t:
            continue  # Chỉ tính tốc độ khi có mẫu pose mới.
        dt = stamp - old_t
        speed = float(np.linalg.norm(p - old_p) / dt)
        xy_error = float(np.linalg.norm(p[:2] - target[:2]))
        z_error = float(abs(p[2] - target[2]))
        ok = (dt <= 0.15 and xy_error < 0.01 and z_error < 0.005
              and speed < 0.02 and box[2, 2] > np.cos(np.deg2rad(5)))
        if ok:
            if stable_since is None:
                stable_since = old_t
            if stamp - stable_since >= 0.5:
                return {"position": p.tolist(), "xy_error_m": xy_error,
                        "z_error_m": z_error, "speed_estimate_m_s": speed,
                        "stable_duration_s": stamp - stable_since}
        else:
            stable_since = None
        previous = (stamp, p)
    raise RuntimeError("Hộp chưa ổn định đúng đích trong thời gian cho phép")


def move_line(node, sim, joints, end, label):
    length = node.meta["tcp_length"]
    start, goals = line_goals(node.q, end, joints, node.lower, node.upper, length)
    refresh(node, sim)
    old_guard = node.guard
    old_path_check = node.path_check

    def guard():
        if old_guard is not None:
            old_guard()
        tcp, _ = sim.scene()
        if corridor_error(tcp[:3, 3], start, end) > 0.008:
            raise RuntimeError("TCP phản hồi lệch hành lang hơn 8 mm")

    node.guard = guard
    node.path_check = lambda qs: check_path(qs, start, end, joints, length)
    try:
        for i, q_goal in enumerate(goals):
            node.move(q_goal, f"{label}_{i + 1}")
            node.dwell(0.15)
        expected = transform(end, [np.pi, 0, 0])
        error = pose_error(expected, sim.scene()[0])
        if (np.linalg.norm(error[:3]) > 0.002
                or np.linalg.norm(error[3:]) > np.deg2rad(1)):
            raise RuntimeError("TCP chưa đến đúng pose cuối chặng")
    finally:
        node.guard = old_guard
        node.path_check = old_path_check


def run_task(node, sim, joints, case, result):
    """Sáu pha lớn; lỗi ở pha nào thì không chuyển pha kế tiếp."""
    expected_pick = np.asarray(case["pick_center"], dtype=float)
    goal = np.asarray(case["goal_center"], dtype=float)
    side = case["side"]
    result["events"] = []

    def phase(name):
        result["phase"] = name
        result["events"].append({"phase": name, "sim_time": node.now()})
        print("PHASE:", name, flush=True)

    phase("RESET_CHECK")
    node.ready()
    sim.ready()
    base = sim.world_pose("base_link")[0]
    if not np.allclose(base, np.eye(4), atol=1e-5):
        raise RuntimeError("Bài này yêu cầu base_link trùng hệ world")
    if np.max(np.abs(node.q - node.meta["home_q"])) > 0.02:
        raise RuntimeError("Cần khởi động một Gazebo mới ở home")
    sim.detach()  # Plugin mặc định bắt đầu gắn; phải nhả và nhận xác nhận.
    result["reset"] = settle(node, sim, expected_pick)
    if sim.state != "detached":
        raise RuntimeError("Reset chưa xác nhận detached")
    result["reset_ok"] = True
    if case.get("reset_only", False):
        result["status"] = "reset_pass"
        return

    tcp, box = sim.scene()
    pick = box[:3, 3].copy()
    points = waypoints(pick, goal, side)
    result["waypoints"] = {k: v.tolist() for k, v in points.items()}

    phase("APPROACH")
    move_line(node, sim, joints, points["above_pick"], "above_pick")
    move_line(node, sim, joints, points["pick"], "descend")

    phase("GRASP")
    node.dwell(0.2)
    sim.attach()
    tcp, box = sim.scene()
    held_pose = np.linalg.inv(tcp) @ box
    base_guard = node.guard

    def held_guard():
        if base_guard is not None:
            base_guard()
        tcp_now, box_now = sim.scene()
        error = pose_error(held_pose, np.linalg.inv(tcp_now) @ box_now)
        if (sim.state != "attached" or np.linalg.norm(error[:3]) > 0.005
                or np.linalg.norm(error[3:]) > np.deg2rad(3)):
            raise RuntimeError("Mất trạng thái gắn hoặc vật lệch tương đối với TCP")

    node.guard = held_guard
    try:
        phase("LIFT")
        move_line(node, sim, joints, points["lift"], "lift")
        node.dwell(0.3)
        lifted = sim.scene()[1][:3, 3]
        result["lift_height_m"] = float(lifted[2] - pick[2])
        if result["lift_height_m"] < 0.10:
            raise RuntimeError("Vật chưa nâng ít nhất 10 cm")

        phase("TRANSFER")
        move_line(node, sim, joints, points["above_goal"], "transfer")

        phase("PLACE")
        move_line(node, sim, joints, points["place"], "lower")
        node.dwell(0.2)
    finally:
        node.guard = base_guard

    sim.detach()
    result["release"] = settle(node, sim, goal)
    phase("RETREAT")
    move_line(node, sim, joints, points["retreat"], "retreat")
    # Kiểm lại sau khi tay đã rời vật, tránh chấm điểm ngay khi vừa nhả.
    result["final"] = settle(node, sim, goal)
    if sim.state != "detached":
        raise RuntimeError("Chưa nhả vật")
    result["status"] = "success"
    phase("DONE")