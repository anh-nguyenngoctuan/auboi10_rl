"""Lấy tham số một episode và tạo cảnh Gazebo riêng; không sửa cảnh đang chạy."""
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
import numpy as np


def sample_domain(rng, mode='nominal'):
    if mode not in ('nominal', 'train'):
        raise ValueError('mode phải là nominal hoặc train')
    training = mode == 'train'
    return {
        'mass': float(rng.uniform(0.08, 0.18)) if training else 0.12,
        'friction': float(rng.uniform(0.4, 1.0)) if training else 0.7,
        'sigma_q': 0.001 if training else 0.0,
        'sigma_v': 0.002 if training else 0.0,
        'sigma_p': 0.0007 if training else 0.0,
        'delay': float(rng.uniform(0, 0.08)) if training else 0.0,
        'pick_offset': rng.uniform(-0.005, 0.005, 2).tolist() if training else [0., 0.],
        'goal_offset': rng.uniform(-0.005, 0.005, 2).tolist() if training else [0., 0.],
    }


def create_case(source, target, domain):
    source, target = Path(source), Path(target)
    target.mkdir(parents=True, exist_ok=False)
    for name in ('aubo_i10_sim.urdf', 'robot_metadata.json', 'pick_place_world.sdf'):
        shutil.copy2(source / name, target / name)
    path = target / 'pick_place_world.sdf'
    tree = ET.parse(path)
    world = tree.getroot().find('world')
    if world is None or world.get('name') != 'aubo_lab':
        raise ValueError('Cần world aubo_lab')
    table = world.find("model[@name='table']")
    box = world.find("model[@name='task_box']")
    marker = world.find("model[@name='goal_marker']")
    if any(x is None for x in (table, box, marker)):
        raise ValueError('Thiếu table/task_box/goal_marker')
    tp = np.fromstring(table.findtext('pose'), sep=' ')
    size = np.fromstring(table.findtext('link/collision/geometry/box/size'), sep=' ')
    if tp.shape != (6,) or size.shape != (3,):
        raise ValueError('Sai cấu trúc bàn')
    if not np.allclose(size, [0.4, 0.7, 0.3]) or not np.allclose(tp, [.55, 0, .15, 0, 0, 0]):
        raise ValueError('Cần bàn đã sửa: size 0.40 0.70 0.30; pose .55 0 .15 0 0 0')
    side = .04
    box_size = np.fromstring(box.findtext('link/collision/geometry/box/size'), sep=' ')
    if box_size.shape != (3,) or not np.allclose(box_size, side):
        raise ValueError('Bài này dùng hộp cạnh .04 m')
    top = float(tp[2] + size[2] / 2)
    pick = np.r_[np.array([.55, -.12]) + domain['pick_offset'], top + side / 2]
    goal = np.r_[np.array([.55, .15]) + domain['goal_offset'], top + side / 2]
    for p in (pick, goal):
        if np.any(np.abs(p[:2] - tp[:2]) + .04 > size[:2] / 2):
            raise ValueError('Vị trí gần mép bàn')
    box.find('pose').text = f'{pick[0]} {pick[1]} {pick[2]+.005} 0 0 0'
    marker.find('pose').text = f'{goal[0]} {goal[1]} {top+.0015} 0 0 0'
    mass, mu = domain['mass'], domain['friction']
    if not np.isfinite([mass, mu]).all() or mass <= 0 or mu < 0:
        raise ValueError('Khối lượng/ma sát không hợp lệ')
    inertial = box.find('link/inertial')
    inertial.find('mass').text = str(mass)
    for key in ('ixx', 'iyy', 'izz'):
        inertial.find('inertia/' + key).text = str(mass * side**2 / 6)
    for key in ('ixy', 'ixz', 'iyz'):
        inertial.find('inertia/' + key).text = '0'
    ode = box.find('link/collision/surface/friction/ode')
    if ode is None:
        raise ValueError('Thiếu cấu hình friction/ode')
    for key in ('mu', 'mu2'):
        ode.find(key).text = str(mu)
    ET.indent(tree, space='  ')
    tree.write(path, encoding='utf-8', xml_declaration=True)
    metadata_path = target / 'robot_metadata.json'
    metadata = json.loads(metadata_path.read_text(encoding='utf-8'))
    metadata.update(mass=mass, friction=mu)
    metadata_path.write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    case = {'side': side, 'pick_center': pick.tolist(), 'goal_center': goal.tolist(),
            'table_top': top, 'domain': domain, 'gripper_model': 'ideal_fixed_constraint'}
    (target / 'case.json').write_text(json.dumps(case, indent=2), encoding='utf-8')
    return case
