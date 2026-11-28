import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from aubo_course.kinematics import (
    JOINT_NAMES,
    read_joints,
    read_joint_limits,
    transform,
    fk,
    pose_error,
    ik,
)


def element(parent, tag, text=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)

    if text is not None:
        node.text = str(text)

    return node


def save_xml(root, path):
    ET.indent(root, space="  ")

    ET.ElementTree(root).write(
        path,
        encoding="utf-8",
        xml_declaration=True,
    )


def material(visual, color):
    mat = element(visual, "material")

    element(mat, "ambient", color)
    element(mat, "diffuse", color)


def box_sdf(name, xyz, side=0.04, mass=0.12, friction=0.7):
    if side <= 0 or mass <= 0 or friction < 0:
        raise ValueError("Invalid box parameters")

    model = ET.Element("model", {"name": name})

    element(
        model,
        "pose",
        " ".join(map(str, [*xyz, 0, 0, 0])),
    )

    element(model, "static", "false")

    link = element(model, "link", name="box_link")

    inertial = element(link, "inertial")
    element(inertial, "mass", mass)

    inertia = element(inertial, "inertia")

    value = mass * side**2 / 6.0

    for axis in ["ixx", "iyy", "izz"]:
        element(inertia, axis, value)

    for axis in ["ixy", "ixz", "iyz"]:
        element(inertia, axis, 0)

    for kind in ["collision", "visual"]:
        shape = element(link, kind, name=kind)

        geometry = element(shape, "geometry")
        box = element(geometry, "box")

        element(box, "size", f"{side} {side} {side}")

        if kind == "collision":
            surface = element(shape, "surface")
            friction_tag = element(surface, "friction")
            ode = element(friction_tag, "ode")

            element(ode, "mu", friction)
            element(ode, "mu2", friction)

        else:
            material(shape, "0.9 0.25 0.1 1")
        poses = element(
        model, "plugin",
        filename="gz-sim-pose-publisher-system",
        name="gz::sim::systems::PosePublisher",
    )
    element(poses, "publish_model_pose", "true")
    element(poses, "publish_link_pose", "false")
    element(poses, "use_pose_vector_msg", "true")
    element(poses, "static_publisher", "false")
    element(poses, "update_frequency", 20)

    return model



def static_box(world, name, xyz, size, color):
    model = element(world, "model", name=name)

    element(model, "static", "true")

    element(
        model,
        "pose",
        " ".join(map(str, [*xyz, 0, 0, 0])),
    )

    link = element(model, "link", name="link")

    for kind in ["collision", "visual"]:
        shape = element(link, kind, name=kind)

        geometry = element(shape, "geometry")
        box = element(geometry, "box")

        element(box, "size", " ".join(map(str, size)))

        if kind == "visual":
            material(shape, color)


def make_world(config):
    sdf = ET.Element("sdf", {"version": "1.9"})

    world = element(
        sdf,
        "world",
        name=config["world_name"],
    )

    physics = element(
        world,
        "physics",
        name="physics",
        type="ignored",
    )

    element(physics, "max_step_size", 0.001)
    element(physics, "real_time_factor", 0.5)

    element(world, "gravity", "0 0 -9.81")

    plugins = {
        "Physics": "physics",
        "UserCommands": "user-commands",
        "SceneBroadcaster": "scene-broadcaster",
    }

    for name, filename in plugins.items():
        element(
            world,
            "plugin",
            filename=f"gz-sim-{filename}-system",
            name=f"gz::sim::systems::{name}",
        )

    scene = element(world, "scene")

    element(scene, "ambient", "0.5 0.5 0.5 1")
    element(scene, "background", "0.78 0.84 0.9 1")

    light = element(
        world,
        "light",
        name="sun",
        type="directional",
    )

    element(light, "pose", "0 0 8 0 0 0")
    element(light, "diffuse", "0.9 0.9 0.9 1")
    element(light, "specular", "0.2 0.2 0.2 1")
    element(light, "direction", "-0.5 0.2 -1")

    static_box(
        world,
        "floor",
        [0, 0, -0.025],
        [6, 6, 0.05],
        "0.65 0.68 0.7 1",
    )

    table = config["table"]

    tx, ty = table["center_xy"]
    sx, sy = table["size_xy"]
    top = table["top_z"]

    static_box(
        world,
        "table",
        [tx, ty, top / 2],
        [sx, sy, top],
        "0.45 0.32 0.2 1",
    )

    box = config["box"]

    bx, by = box["center_xy"]

    world.append(
        box_sdf(
            "task_box",
            [bx, by, top + box["side"] / 2 + 0.005],
            box["side"],
            box["mass"],
            box["friction"],
        )
    )

    goal = element(world, "model", name="goal_marker")

    element(goal, "static", "true")

    gx, gy = config["goal_xy"]

    element(
        goal,
        "pose",
        f"{gx} {gy} {top + 0.0015} 0 0 0",
    )

    link = element(goal, "link", name="link")
    visual = element(link, "visual", name="marker")

    cylinder = element(
        element(visual, "geometry"),
        "cylinder",
    )

    element(cylinder, "radius", 0.04)
    element(cylinder, "length", 0.002)

    material(visual, "0.1 0.8 0.25 0.8")

    return sdf


def generate(project, assets):
    project = Path(project).resolve()
    assets = Path(assets).resolve()

    config = yaml.safe_load(
        (project / "config/task.yaml").read_text()
    )

    if (
        config["world_name"] != "aubo_lab"
        or config["robot_name"] != "aubo_i10"
    ):
        raise ValueError(
            "Keep aubo_lab/aubo_i10 for this lesson"
        )

    source = (
        project
        / "external/aubo_description/urdf/aubo_i10.urdf"
    )

    joints = read_joints(source)
    low, high = read_joint_limits(source)

    tcp_length = float(config["tcp_length"])

    target = transform(
        config["home_position"],
        config["home_rpy"],
    )

    home = ik(
        target,
        config["ik_seed"],
        joints,
        low,
        high,
        tcp_length=tcp_length,
    )

    residual = pose_error(
        target,
        fk(home, joints, tcp_length),
    )

    if (
        np.linalg.norm(residual[:3]) >= 1e-4
        or np.linalg.norm(residual[3:]) >= np.deg2rad(0.5)
    ):
        raise RuntimeError("Home IK check failed")

    assets.mkdir(parents=True, exist_ok=True)

    robot = ET.parse(source).getroot()
    robot.set("name", config["robot_name"])

    for node in list(robot):
        if node.tag not in {"link", "joint", "material"}:
            robot.remove(node)

    for joint in robot.findall("joint"):
        for extra in list(joint):
            if extra.tag == "property":
                joint.remove(extra)

        limit = joint.find("limit")

        if limit is not None:
            limit.attrib.pop("start_stop", None)

    for mesh in robot.findall(".//mesh"):
        uri = mesh.get("filename")

        prefix = "package://aubo_description/"

        if not uri.startswith(prefix):
            raise ValueError(f"Unsupported mesh URI: {uri}")

        file = (
            project
            / "external/aubo_description"
            / uri[len(prefix):]
        )

        if not file.is_file():
            raise FileNotFoundError(file)

        mesh.set("filename", file.as_uri())

    for i, mat in enumerate(
        robot.findall(".//visual/material")
    ):
        if not mat.get("name"):
            mat.set("name", f"aubo_material_{i}")

    tcp = element(robot, "link", name="tcp_link")

    inertial = element(tcp, "inertial")

    element(
        inertial,
        "origin",
        xyz=f"0 0 {-tcp_length / 2}",
        rpy="0 0 0",
    )

    tool_mass = 0.15
    radius = 0.012

    element(inertial, "mass", value=str(tool_mass))

    transverse = (
        tool_mass * (3 * radius**2 + tcp_length**2) / 12
    )

    axial = tool_mass * radius**2 / 2

    element(
        inertial,
        "inertia",
        ixx=str(transverse),
        iyy=str(transverse),
        izz=str(axial),
        ixy="0",
        ixz="0",
        iyz="0",
    )

    for kind in ["visual", "collision"]:
        shape = element(tcp, kind)

        element(
            shape,
            "origin",
            xyz=f"0 0 {-tcp_length / 2}",
            rpy="0 0 0",
        )

        element(
            element(shape, "geometry"),
            "cylinder",
            radius=str(radius),
            length=str(tcp_length),
        )

        if kind == "visual":
            mat = element(
                shape,
                "material",
                name="tool_dark",
            )

            element(
                mat,
                "color",
                rgba="0.12 0.15 0.18 1",
            )

    joint = element(
        robot,
        "joint",
        name="tcp_joint",
        type="fixed",
    )

    element(joint, "parent", link="wrist3_Link")
    element(joint, "child", link="tcp_link")

    element(
        joint,
        "origin",
        xyz=f"0 0 {tcp_length}",
        rpy="0 0 0",
    )

    keep = element(
        robot,
        "gazebo",
        reference="tcp_joint",
    )

    element(keep, "preserveFixedJoint", "true")

    for link in robot.findall("link"):
        if link.get("name") != "world":
            tag = element(
                robot,
                "gazebo",
                reference=link.get("name"),
            )

            element(tag, "selfCollide", "true")

    control = element(
        robot,
        "ros2_control",
        name="GazeboSimSystem",
        type="system",
    )

    element(
        element(control, "hardware"),
        "plugin",
        "gz_ros2_control/GazeboSimSystem",
    )

    for i, name in enumerate(JOINT_NAMES):
        controlled = element(
            control,
            "joint",
            name=name,
        )

        command = element(
            controlled,
            "command_interface",
            name="position",
        )

        element(command, "param", low[i], name="min")
        element(command, "param", high[i], name="max")

        position = element(
            controlled,
            "state_interface",
            name="position",
        )

        element(
            position,
            "param",
            home[i],
            name="initial_value",
        )

        element(
            controlled,
            "state_interface",
            name="velocity",
        )

    gazebo = element(robot, "gazebo")
    gripper = element(
        gazebo, "plugin",
        filename="gz-sim-detachable-joint-system",
        name="gz::sim::systems::DetachableJoint",
    )
    element(gripper, "parent_link", "tcp_link")
    element(gripper, "child_model", "task_box")
    element(gripper, "child_link", "box_link")
    element(gripper, "attach_topic", "/gripper/attach")
    element(gripper, "detach_topic", "/gripper/detach")
    element(gripper, "output_topic", "/gripper/state")

    plugin = element(
        gazebo,
        "plugin",
        filename="libgz_ros2_control-system.so",
        name="gz_ros2_control::GazeboSimROS2ControlPlugin",
    )

    element(
        plugin,
        "parameters",
        str(project / "config/controllers.yaml"),
    )

    element(plugin, "robot_param", "robot_description")
    element(plugin, "robot_param_node", "robot_state_publisher")
    element(plugin, "hold_joints", "true")

    poses = element(
        gazebo,
        "plugin",
        filename="gz-sim-pose-publisher-system",
        name="gz::sim::systems::PosePublisher",
    )

    settings = {
        "publish_link_pose": "true",
        "publish_model_pose": "true",
        "publish_nested_model_pose": "false",
        "use_pose_vector_msg": "true",
        "static_publisher": "false",
        "update_frequency": "20",
    }

    for tag, value in settings.items():
        element(poses, tag, value)

    save_xml(
        robot,
        assets / "aubo_i10_sim.urdf",
    )

    save_xml(
        make_world(config),
        assets / "pick_place_world.sdf",
    )

    metadata = {
        "source_urdf": str(source),
        "tcp_length": tcp_length,
        "joint_names": JOINT_NAMES,
        "home_q": home.tolist(),
        "home_T": fk(home, joints, tcp_length).tolist(),
    }

    (assets / "robot_metadata.json").write_text(
        json.dumps(metadata, indent=2),
        encoding="utf-8",
    )

    print("Assets:", assets)
    print("Home q [rad]:", home)
    print("Home TCP [m]:", fk(home, joints, tcp_length)[:3, 3])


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

    generate(project, assets)


if __name__ == "__main__":
    main()