"""
webots.launch.py
================
Launches Webots R2023b simulation with the dual-arm world and spins up
webots_ros2_driver nodes for both UR5e arms.

Fixed for ROS 2 Jazzy + webots_ros2: WebotsLauncher requires a resolved
string path (not a LaunchConfiguration substitution) at construction time.

CLI usage:
  ros2 launch dual_arm_bringup webots.launch.py
  ros2 launch dual_arm_bringup webots.launch.py gui:=false   # headless
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    LogInfo,
    EmitEvent,
    OpaqueFunction,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.events import Shutdown as ShutdownEvent
from launch.substitutions import (
    LaunchConfiguration,
    Command,
    FindExecutable,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():

    # -------------------------------------------------------------------------
    # Resolve package paths at generation time (required by WebotsLauncher
    # in Jazzy — it calls os.stat() immediately, before substitutions resolve)
    # -------------------------------------------------------------------------
    pkg_webots      = get_package_share_directory("dual_arm_webots")
    pkg_description = get_package_share_directory("dual_arm_description")

    default_world = os.path.join(pkg_webots, "worlds", "dual_arm_world.wbt")
    urdf_xacro    = os.path.join(pkg_description, "urdf", "dual_arm.urdf.xacro")
    params_arm_a  = os.path.join(pkg_webots, "config", "webots_params_arm_a.yaml")
    params_arm_b  = os.path.join(pkg_webots, "config", "webots_params_arm_b.yaml")

    # -------------------------------------------------------------------------
    # Launch arguments
    # -------------------------------------------------------------------------
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch Webots with GUI (true) or headless (false).",
    )

    # -------------------------------------------------------------------------
    # Generate URDF via xacro
    # -------------------------------------------------------------------------
    # Wrap path in quotes to handle spaces in directory names (e.g. "New folder")
    robot_description_content = Command(
        [FindExecutable(name="xacro"), ' "', urdf_xacro, '"']
    )
    # Jazzy requires explicit str typing — XML is not valid YAML
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # -------------------------------------------------------------------------
    # Webots Simulator  (world= must be a resolved string in Jazzy)
    # -------------------------------------------------------------------------
    webots = WebotsLauncher(
        world=default_world,
        ros2_supervisor=True,
        mode="realtime",
    )

    # -------------------------------------------------------------------------
    # webots_ros2_driver — Arm A
    # -------------------------------------------------------------------------
    arm_a_driver = WebotsController(
        robot_name="arm_a",
        parameters=[
            robot_description,
            params_arm_a,
            {"use_sim_time": True},
        ],
        namespace="arm_a",
    )

    # -------------------------------------------------------------------------
    # webots_ros2_driver — Arm B
    # -------------------------------------------------------------------------
    arm_b_driver = WebotsController(
        robot_name="arm_b",
        parameters=[
            robot_description,
            params_arm_b,
            {"use_sim_time": True},
        ],
        namespace="arm_b",
    )

    # -------------------------------------------------------------------------
    # Robot State Publisher
    # -------------------------------------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    # -------------------------------------------------------------------------
    # Controller spawners — fired after their driver process starts
    # -------------------------------------------------------------------------
    def make_spawner(controller_name, namespace):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                controller_name,
                "--controller-manager", f"/{namespace}/controller_manager",
                "--controller-manager-timeout", "30",
            ],
            output="screen",
            parameters=[{"use_sim_time": True}],
        )

    arm_a_jsb = make_spawner("arm_a_joint_state_broadcaster",        "arm_a")
    arm_a_jtc = make_spawner("arm_a_joint_trajectory_controller",    "arm_a")
    arm_b_jsb = make_spawner("arm_b_joint_state_broadcaster",        "arm_b")
    arm_b_jtc = make_spawner("arm_b_joint_trajectory_controller",    "arm_b")

    arm_a_jsb_on_start = RegisterEventHandler(
        OnProcessStart(target_action=arm_a_driver, on_start=[arm_a_jsb])
    )
    arm_a_jtc_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=arm_a_jsb, on_exit=[arm_a_jtc])
    )
    arm_b_jsb_on_start = RegisterEventHandler(
        OnProcessStart(target_action=arm_b_driver, on_start=[arm_b_jsb])
    )
    arm_b_jtc_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=arm_b_jsb, on_exit=[arm_b_jtc])
    )

    # -------------------------------------------------------------------------
    # Shutdown all nodes when Webots exits
    # -------------------------------------------------------------------------
    shutdown_on_webots_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=webots,
            on_exit=[
                LogInfo(msg="Webots exited — shutting down."),
                EmitEvent(event=ShutdownEvent()),
            ],
        )
    )

    return LaunchDescription([
        gui_arg,
        webots,
        arm_a_driver,
        arm_b_driver,
        robot_state_publisher,
        arm_a_jsb_on_start,
        arm_a_jtc_after_jsb,
        arm_b_jsb_on_start,
        arm_b_jtc_after_jsb,
        shutdown_on_webots_exit,
    ])

