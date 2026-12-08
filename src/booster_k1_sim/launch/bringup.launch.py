"""Unified Gazebo Sim 10 + ROS 2 Lyrical bringup launch for Booster K1 (22 DoF)."""

from __future__ import annotations

import os
import subprocess

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_runtime_actions(context, *args, **kwargs):
    del args, kwargs

    pkg_description = get_package_share_directory("booster_k1_description")
    pkg_sim = get_package_share_directory("booster_k1_sim")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    controller = LaunchConfiguration("controller").perform(context)
    web_port = LaunchConfiguration("web_port").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    spawn_z = LaunchConfiguration("spawn_z").perform(context)
    world_path = LaunchConfiguration("world").perform(context)
    robot_ns = LaunchConfiguration("namespace").perform(context).strip("/") or "robot"

    xacro_path = os.path.join(pkg_description, "urdf", "k1_22dof_gazebo.urdf.xacro")
    controllers_yaml_path = os.path.join(pkg_description, "config", "ros2_controllers.yaml")
    cm_params_files_yaml_path = os.path.join(pkg_description, "cm_params_files.yaml")
    bridge_yaml_path = os.path.join(pkg_sim, "config", "ros_gz_bridge.yaml")

    robot_description_xml = subprocess.check_output(
        [
            "xacro",
            xacro_path,
            f"controllers_yaml:={controllers_yaml_path}",
            f"cm_params_files_yaml:={cm_params_files_yaml_path}",
        ],
        text=True,
    )

    gz_args = f"-r -s --headless-rendering {world_path}" if headless else f"-r {world_path}"

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={
            "gz_args": gz_args,
            "on_exit_shutdown": "true",
        }.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": robot_description_xml,
                "use_sim_time": use_sim_time,
            }
        ],
    )

    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        sigterm_timeout="5",
        sigkill_timeout="5",
        parameters=[
            {
                "config_file": bridge_yaml_path,
                "use_sim_time": use_sim_time,
            }
        ],
        remappings=[("/robot/odom", f"/{robot_ns}/odom")],
    )

    ros_gz_image = Node(
        package="ros_gz_image",
        executable="image_bridge",
        name="ros_gz_image",
        output="screen",
        sigterm_timeout="5",
        sigkill_timeout="5",
        arguments=["/rgbd_camera/image", "/rgbd_camera/depth_image"],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_booster_k1",
        output="screen",
        arguments=[
            "-world",
            "k1_arena",
            "-name",
            "booster_k1",
            "-topic",
            "robot_description",
            "-x",
            "0.0",
            "-y",
            "0.0",
            "-z",
            spawn_z,
        ],
    )

    controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_controllers",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "joint_effort_controller",
            "--controller-manager",
            "/controller_manager",
            "--param-file",
            controllers_yaml_path,
            "--controller-manager-timeout",
            "30",
        ],
    )

    load_controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[controllers_spawner],
        )
    )

    actions = [
        gz_sim,
        robot_state_publisher,
        ros_gz_bridge,
        ros_gz_image,
        spawn_robot,
        load_controllers_after_spawn,
    ]

    try:
        get_package_share_directory("booster_k1_control")
        actions.append(
            LogInfo(
                msg=(
                    f"[booster_k1_sim] booster_k1_control rilevato "
                    f"(controller={controller}, web_port={web_port})."
                )
            )
        )
    except PackageNotFoundError:
        actions.append(
            LogInfo(
                msg=(
                    "[booster_k1_sim] Solo simulatore avviato (booster_k1_control non ancora "
                    f"installato; controller={controller}, web_port={web_port})."
                )
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    pkg_description = get_package_share_directory("booster_k1_description")
    pkg_sim = get_package_share_directory("booster_k1_sim")

    default_world = os.path.join(pkg_sim, "worlds", "k1_arena.sdf")
    fastdds_xml_path = os.path.join(pkg_sim, "config", "fastdds_shm.xml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                choices=["true", "false"],
                description="Run Gazebo Sim 10 server-only with headless ogre2 rendering.",
            ),
            DeclareLaunchArgument(
                "controller",
                default_value="rl_onnx",
                choices=["rl_onnx", "pinocchio_pd"],
                description="Low-level control backend for RobotBody (Phase 4+).",
            ),
            DeclareLaunchArgument(
                "web_port",
                default_value="8080",
                description="Port for FastAPI UserInterface web dashboard (Phase 6+).",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                choices=["true", "false"],
                description="Use Gazebo /clock simulation time across ROS 2 nodes.",
            ),
            DeclareLaunchArgument(
                "use_fastdds_shm",
                default_value="true",
                choices=["true", "false"],
                description="Enable FastDDS localhost Shared Memory XML transport profile.",
            ),
            DeclareLaunchArgument(
                "spawn_z",
                default_value="0.555",
                description="Initial trunk spawn height [m] above ground plane.",
            ),
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Absolute path to the Gazebo SDF world file.",
            ),
            DeclareLaunchArgument(
                "namespace",
                default_value="robot",
                description="ROS 2 namespace for robot-agnostic topics (/<namespace>/...).",
            ),
            SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
            SetEnvironmentVariable(
                "FASTDDS_DEFAULT_PROFILES_FILE",
                fastdds_xml_path,
                condition=IfCondition(LaunchConfiguration("use_fastdds_shm")),
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                os.path.dirname(pkg_description),
                prepend=True,
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_RESOURCE_PATH",
                os.path.join(pkg_sim, "worlds"),
                prepend=True,
            ),
            AppendEnvironmentVariable(
                "GZ_SIM_SYSTEM_PLUGIN_PATH",
                "/opt/ros/lyrical/lib",
                prepend=True,
            ),
            OpaqueFunction(function=_build_runtime_actions),
        ]
    )
