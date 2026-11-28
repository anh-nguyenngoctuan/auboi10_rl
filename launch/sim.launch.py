import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    EmitEvent,
    LogInfo,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def start(context):
    assets = Path(
        LaunchConfiguration("assets").perform(context)
    ).expanduser()

    gui = (
        LaunchConfiguration("gui").perform(context).lower()
        == "true"
    )

    share = Path(
        get_package_share_directory("aubo_student")
    )

    robot = assets / "aubo_i10_sim.urdf"
    world = assets / "pick_place_world.sdf"

    if not robot.is_file() or not world.is_file():
        raise RuntimeError("Run aubo_course.assets first")

    command = ["gz", "sim", "-r", "-v", "3"]

    if not gui:
        command.append("-s")

    command.append(str(world))

    simulator = ExecuteProcess(
        cmd=command,
        output="screen",
    )

    publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot.read_text(),
            "use_sim_time": True,
        }],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="aubo_bridge",
        output="screen",
        parameters=[{
            "config_file": str(share / "config/bridge.yaml"),
            "use_sim_time": True,
        }],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_aubo",
        output="screen",
        arguments=[
            "-world", "aubo_lab",
            "-name", "aubo_i10",
            "-file", str(robot),
        ],
    )

    common = [
        "--controller-manager", "/controller_manager",
        "--controller-manager-timeout", "120",
        "--switch-timeout", "30",
    ]

    state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["joint_state_broadcaster", *common],
    )

    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=["arm_controller", *common],
    )

    def after_spawn(event, context):
        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(reason="Spawn robot failed")
                )
            ]

        return [state_spawner]

    def after_states(event, context):
        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(reason="Broadcaster failed")
                )
            ]

        return [arm_spawner]

    def after_arm(event, context):
        if event.returncode != 0:
            return [
                EmitEvent(
                    event=Shutdown(reason="Arm controller failed")
                )
            ]

        return [
            LogInfo(msg="Controllers loaded. Check their status.")
        ]

    return [
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn,
                on_exit=after_spawn,
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=state_spawner,
                on_exit=after_states,
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=arm_spawner,
                on_exit=after_arm,
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=simulator,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(reason="Gazebo stopped")
                    )
                ],
            )
        ),

        publisher,
        bridge,
        simulator,
        spawn,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            choices=["true", "false"],
        ),

        DeclareLaunchArgument(
            "assets",
            default_value=os.environ.get(
                "AUBO_ASSET_DIR",
                str((Path.cwd() / ".runtime/source")),
            ),
        ),

        OpaqueFunction(function=start),
    ])