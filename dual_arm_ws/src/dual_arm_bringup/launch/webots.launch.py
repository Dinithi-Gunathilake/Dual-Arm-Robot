"""
webots.launch.py
================
Launches Webots R2023b simulation with the dual-arm world and spins up
webots_ros2_driver nodes for both UR5e arms plus an E-puck swarm driver.

Nodes launched:
  - webots          : Webots simulator (WebotsLauncher)
  - arm_a_driver    : webots_ros2_driver for Arm A  → /arm_a/*
  - arm_b_driver    : webots_ros2_driver for Arm B  → /arm_b/*
  - robot_state_pub : robot_state_publisher (publishes TF from URDF)
  - event_handler   : ShutdownOnProcessExit(webots)

CLI usage:
  ros2 launch dual_arm_bringup webots.launch.py
  ros2 launch dual_arm_bringup webots.launch.py world:=<path/to/custom.wbt>
  ros2 launch dual_arm_bringup webots.launch.py gui:=false   # headless
"""

import os
import pathlib

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    ExecuteProcess,
    LogInfo,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import (
    LaunchConfiguration,
    Command,
    FindExecutable,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():

    # -------------------------------------------------------------------------
    # Launch arguments
    # -------------------------------------------------------------------------
    pkg_dual_arm_webots     = FindPackageShare("dual_arm_webots")
    pkg_dual_arm_description = FindPackageShare("dual_arm_description")

    world_arg = DeclareLaunchArgument(
        "world",
        default_value=PathJoinSubstitution(
            [pkg_dual_arm_webots, "worlds", "dual_arm_world.wbt"]
        ),
        description="Path to the Webots .wbt world file.",
    )

    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch Webots with GUI (true) or headless (false).",
    )

    ros2_control_arg = DeclareLaunchArgument(
        "use_ros2_control",
        default_value="true",
        description="Enable ros2_control hardware interface via webots_ros2_control.",
    )

    # -------------------------------------------------------------------------
    # Generate URDF via xacro at launch-time
    # -------------------------------------------------------------------------
    robot_description_content = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            PathJoinSubstitution(
                [pkg_dual_arm_description, "urdf", "dual_arm.urdf.xacro"]
            ),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # -------------------------------------------------------------------------
    # Webots Simulator
    # -------------------------------------------------------------------------
    webots = WebotsLauncher(
        world=LaunchConfiguration("world"),
        ros2_supervisor=True,
        mode="realtime",
    )

    # -------------------------------------------------------------------------
    # webots_ros2_driver — Arm A
    # Maps Webots robot "arm_a" to ROS 2 namespace /arm_a
    # -------------------------------------------------------------------------
    arm_a_driver = WebotsController(
        robot_name="arm_a",
        parameters=[
            robot_description,
            PathJoinSubstitution(
                [pkg_dual_arm_webots, "config", "webots_params_arm_a.yaml"]
            ),
            {"use_sim_time": True},
        ],
        namespace="arm_a",
        remappings=[
            ("/arm_a/joint_states", "/arm_a/joint_states"),
            ("/arm_a/robot_description", "/arm_a/robot_description"),
        ],
    )

    # -------------------------------------------------------------------------
    # webots_ros2_driver — Arm B
    # -------------------------------------------------------------------------
    arm_b_driver = WebotsController(
        robot_name="arm_b",
        parameters=[
            robot_description,
            PathJoinSubstitution(
                [pkg_dual_arm_webots, "config", "webots_params_arm_b.yaml"]
            ),
            {"use_sim_time": True},
        ],
        namespace="arm_b",
        remappings=[
            ("/arm_b/joint_states", "/arm_b/joint_states"),
            ("/arm_b/robot_description", "/arm_b/robot_description"),
        ],
    )

    # -------------------------------------------------------------------------
    # Robot State Publisher (publishes TF tree from URDF + joint_states)
    # Single global RSP for the full dual-arm URDF
    # -------------------------------------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": True},
        ],
    )

    # -------------------------------------------------------------------------
    # Controller spawners (activate after arm drivers are ready)
    # Spawned via ros2_control spawner utility
    # -------------------------------------------------------------------------
    def make_controller_spawner(controller_name, namespace):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                controller_name,
                "--controller-manager",
                f"/{namespace}/controller_manager",
                "--controller-manager-timeout",
                "30",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

    arm_a_jsb_spawner = make_controller_spawner(
        "arm_a_joint_state_broadcaster", "arm_a"
    )
    arm_a_jtc_spawner = make_controller_spawner(
        "arm_a_joint_trajectory_controller", "arm_a"
    )
    arm_b_jsb_spawner = make_controller_spawner(
        "arm_b_joint_state_broadcaster", "arm_b"
    )
    arm_b_jtc_spawner = make_controller_spawner(
        "arm_b_joint_trajectory_controller", "arm_b"
    )

    # Delay controller spawners until drivers are running
    arm_a_jsb_on_start = RegisterEventHandler(
        OnProcessStart(
            target_action=arm_a_driver,
            on_start=[arm_a_jsb_spawner],
        )
    )
    arm_a_jtc_on_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_a_jsb_spawner,
            on_exit=[arm_a_jtc_spawner],
        )
    )
    arm_b_jsb_on_start = RegisterEventHandler(
        OnProcessStart(
            target_action=arm_b_driver,
            on_start=[arm_b_jsb_spawner],
        )
    )
    arm_b_jtc_on_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=arm_b_jsb_spawner,
            on_exit=[arm_b_jtc_spawner],
        )
    )

    # -------------------------------------------------------------------------
    # Shutdown all nodes when Webots exits
    # -------------------------------------------------------------------------
    from launch.actions import EmitEvent
    from launch.events import Shutdown as ShutdownEvent

    shutdown_on_webots_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=webots,
            on_exit=[
                LogInfo(msg="Webots exited — shutting down launch."),
                EmitEvent(event=ShutdownEvent()),
            ],
        )
    )

    return LaunchDescription(
        [
            # Arguments
            world_arg,
            gui_arg,
            ros2_control_arg,
            # Simulator
            webots,
            # Drivers
            arm_a_driver,
            arm_b_driver,
            # State publisher
            robot_state_publisher,
            # Controller sequencing
            arm_a_jsb_on_start,
            arm_a_jtc_on_jsb,
            arm_b_jsb_on_start,
            arm_b_jtc_on_jsb,
            # Lifecycle
            shutdown_on_webots_exit,
        ]
    )

