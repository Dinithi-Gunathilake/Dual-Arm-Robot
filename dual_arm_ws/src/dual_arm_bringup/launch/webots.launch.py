"""
webots.launch.py
================
Launches Webots R2025a + ROS 2 Jazzy dual-arm simulation.
"""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    RegisterEventHandler,
    LogInfo,
    EmitEvent,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown as ShutdownEvent
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection


def generate_launch_description():

    pkg_webots      = get_package_share_directory("dual_arm_webots")
    pkg_description = get_package_share_directory("dual_arm_description")

    world_path       = os.path.join(pkg_webots, "worlds", "dual_arm_world.wbt")
    single_xacro     = os.path.join(pkg_description, "urdf", "single_ur5e.urdf.xacro")
    controllers_yaml = os.path.join(pkg_description, "config", "ros2_controllers.yaml")

    # Pre-evaluate single-arm xacro to a real .urdf file for WebotsController
    try:
        urdf_content = subprocess.check_output(
            ["xacro", single_xacro], stderr=subprocess.PIPE
        ).decode("utf-8")
    except subprocess.CalledProcessError as e:
        raise RuntimeError(f"xacro failed:\n{e.stderr.decode()}")

    urdf_tmp_path = os.path.join(tempfile.gettempdir(), "dual_arm_single_ur5e.urdf")
    with open(urdf_tmp_path, "w", encoding="utf-8") as f:
        f.write(urdf_content)

    # -------------------------------------------------------------------------
    # Webots Simulator (ros2_supervisor=False so Webots opens dual_arm_world.wbt
    # directly instead of a /tmp copy, preserving .wbproj overlay layouts)
    # -------------------------------------------------------------------------
    webots = WebotsLauncher(
        world=world_path,
        ros2_supervisor=False,
        mode="realtime",
    )

    # -------------------------------------------------------------------------
    # webots_ros2_driver — Arm A & Arm B
    # -------------------------------------------------------------------------
    arm_a_driver = WebotsController(
        robot_name="arm_a",
        parameters=[
            {"robot_description": urdf_tmp_path},
            {"use_sim_time": False},
            {"set_robot_state_publisher": True},
            controllers_yaml,
        ],
        namespace="arm_a",
    )

    arm_b_driver = WebotsController(
        robot_name="arm_b",
        parameters=[
            {"robot_description": urdf_tmp_path},
            {"use_sim_time": False},
            {"set_robot_state_publisher": True},
            controllers_yaml,
        ],
        namespace="arm_b",
    )

    # -------------------------------------------------------------------------
    # Robot State Publishers (one per arm, with frame_prefix for global TF)
    # -------------------------------------------------------------------------
    arm_a_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="arm_a",
        output="screen",
        parameters=[
            {"robot_description": ParameterValue(urdf_content, value_type=str)},
            {"frame_prefix": "arm_a_"},
            {"use_sim_time": False},
        ],
    )

    arm_b_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="arm_b",
        output="screen",
        parameters=[
            {"robot_description": ParameterValue(urdf_content, value_type=str)},
            {"frame_prefix": "arm_b_"},
            {"use_sim_time": False},
        ],
    )

    # Static transforms placing arm_a_world and arm_b_world in global world
    arm_a_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="arm_a_world_tf",
        arguments=["--x", "-1.05", "--y", "0.0", "--z", "0.0",
                   "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
                   "--frame-id", "world", "--child-frame-id", "arm_a_world"],
        parameters=[{"use_sim_time": False}],
    )

    arm_b_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="arm_b_world_tf",
        arguments=["--x", "1.05", "--y", "0.0", "--z", "0.0",
                   "--roll", "0.0", "--pitch", "0.0", "--yaw", "3.141592653589793",
                   "--frame-id", "world", "--child-frame-id", "arm_b_world"],
        parameters=[{"use_sim_time": False}],
    )

    # -------------------------------------------------------------------------
    # Controller spawners — run strictly sequentially so spawners never
    # contend for the global ros2_control spawner lock.
    # -------------------------------------------------------------------------
    def make_spawner(controller_name, namespace):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                controller_name,
                "--controller-manager", f"/{namespace}/controller_manager",
                "--controller-manager-timeout", "60",
            ],
            output="screen",
        )

    arm_a_jsb = make_spawner("joint_state_broadcaster", "arm_a")
    arm_a_jtc = make_spawner("joint_trajectory_controller", "arm_a")
    arm_b_jsb = make_spawner("joint_state_broadcaster", "arm_b")
    arm_b_jtc = make_spawner("joint_trajectory_controller", "arm_b")

    arm_a_controllers = WaitForControllerConnection(
        target_driver=arm_a_driver,
        nodes_to_start=[arm_a_jsb],
    )
    arm_a_jtc_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=arm_a_jsb, on_exit=[arm_a_jtc])
    )
    arm_b_jsb_after_a = RegisterEventHandler(
        OnProcessExit(target_action=arm_a_jtc, on_exit=[arm_b_jsb])
    )
    arm_b_jtc_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=arm_b_jsb, on_exit=[arm_b_jtc])
    )

    # -------------------------------------------------------------------------
    # Shutdown on Webots exit
    # -------------------------------------------------------------------------
    shutdown_on_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=webots,
            on_exit=[
                LogInfo(msg="Webots exited — shutting down."),
                EmitEvent(event=ShutdownEvent()),
            ],
        )
    )

    return LaunchDescription([
        webots,
        arm_a_driver,
        arm_b_driver,
        arm_a_rsp,
        arm_b_rsp,
        arm_a_tf,
        arm_b_tf,
        arm_a_controllers,
        arm_a_jtc_after_jsb,
        arm_b_jsb_after_a,
        arm_b_jtc_after_jsb,
        shutdown_on_exit,
    ])
