"""Bộ điều phối mở một world mới và đóng cả lượt khi policy kết thúc."""
import hashlib
import json
import os
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    root = Path(os.environ.get("AUBO_PROJECT_DIR", Path.cwd())).resolve()
    folder = root/"runs/validation/policy_selection"
    seed = int(arg("seed"))
    method = arg("method")
    row = json.loads((folder/f"{method}_{seed}.json").read_text())
    assets = Path(row["run_dir"])/"assets"
    if not (assets/"case.json").is_file():
        raise RuntimeError(f"Thiếu case.json của lượt validation: {assets}")
    rtf = ET.parse(assets/"pick_place_world.sdf").findtext("./world/physics/real_time_factor")
    if rtf is None or abs(float(rtf) - 0.5) > 1e-9:
        raise ValueError(f"RTF của world được chọn: {rtf}; cần 0.5")
    model_dir = {"ppo_dr": "ppo_dr_256_a", "ppo_nominal": "pilot_256_a"}[method]
    model = root/"runs"/model_dir/"policy.zip"
    digest = hashlib.sha256(model.read_bytes()).hexdigest()
    manifest = json.loads((folder/"manifest.json").read_text())
    if digest != manifest["models"][method]:
        raise ValueError("SHA-256 checkpoint khác lượt validation")
    profile = dict(seed=seed, sensor_seed=row["sensor_seed"], domain=row["domain"])
    share = Path(get_package_share_directory("aubo_student"))
    cfg = share/"config/inference.yaml"
    run_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    dst = root/"results/ros_demo"/f"{run_id}_{seed}_{arg('fault')}"
    dst.mkdir(parents=True)
    (dst/"manifest.json").write_text(json.dumps(dict(profile=profile, model=str(model),
        model_sha256=digest, assets=str(assets), source_row=str(folder/f"{method}_{seed}.json"),
        fault=arg("fault"), real_time_factor=float(rtf)), indent=2))
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/"launch/sim.launch.py")),
                                    launch_arguments={"assets": str(assets), "gui": arg("gui")}.items())
    adapter = Node(package="aubo_student", executable="gazebo_adapter", name="gazebo_adapter",
                   parameters=[str(cfg), {"fault_test": arg("fault")}], output="screen")
    policy = Node(package="aubo_student", executable="run_policy", name="aubo_policy",
                  parameters=[str(cfg), {"model_path": str(model), "fault_test": arg("fault"),
                      "sensor_profile": ParameterValue(json.dumps(profile), value_type=str)}],
                  output="screen")
    def stop(event, context):
        if context.is_shutdown:
            return []
        return [EmitEvent(event=Shutdown(reason=f"Tiến trình suy luận kết thúc: {event.returncode}"))]
    return [SetEnvironmentVariable("AUBO_ASSET_DIR", str(assets)),
            SetEnvironmentVariable("AUBO_DEMO_OUTPUT", str(dst)),
            SetEnvironmentVariable("GZ_PARTITION", f"aubo_demo_{run_id}"),
            LogInfo(msg=f"Kết quả: {dst}"),
            RegisterEventHandler(OnProcessExit(target_action=policy, on_exit=stop)),
            RegisterEventHandler(OnProcessExit(target_action=adapter, on_exit=stop)),
            sim, adapter, policy]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("seed", default_value="5000"),
        DeclareLaunchArgument("method", default_value="ppo_dr", choices=["ppo_dr", "ppo_nominal"]),
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("fault", default_value="none",
            choices=["none", "missing_pose", "stale_pose", "nan_pose", "outside_goal",
                     "joint_limit", "remote_grasp", "timeout", "drop_joint"]),
        OpaqueFunction(function=start),
    ])