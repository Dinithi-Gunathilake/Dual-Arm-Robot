"""
motion.launch.py
================
Phase 3 Motion Control launch:
  - /arm_a/arm_controller_node : Jacobian IK + /arm_a/track_target action server
  - /arm_b/arm_controller_node : Jacobian IK + /arm_b/track_target action server
"""

import math
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    arm_a_controller = Node(
        package="dual_arm_control",
        executable="arm_controller_node",
        name="arm_controller_node",
        namespace="arm_a",
        output="screen",
        parameters=[{
            "base_x": -1.05,
            "base_y": 0.0,
            "base_z": 0.0,
            "base_yaw": 0.0,
            "default_duration_sec": 1.5,
            "position_only_ik": True,
        }],
    )

    arm_b_controller = Node(
        package="dual_arm_control",
        executable="arm_controller_node",
        name="arm_controller_node",
        namespace="arm_b",
        output="screen",
        parameters=[{
            "base_x": 1.05,
            "base_y": 0.0,
            "base_z": 0.0,
            "base_yaw": math.pi,
            "default_duration_sec": 1.5,
            "position_only_ik": True,
        }],
    )

    return LaunchDescription([
        arm_a_controller,
        arm_b_controller,
    ])

