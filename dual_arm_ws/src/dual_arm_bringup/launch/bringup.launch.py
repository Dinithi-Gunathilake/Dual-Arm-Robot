"""
bringup.launch.py
=================
Master bringup launcher — includes webots.launch.py and can optionally
include vision, control, and orchestration sub-launches as later phases
are added. Serves as the single entry point for the full system.

Usage:
  # Phase 1 (Webots + arms only):
  ros2 launch dual_arm_bringup bringup.launch.py

  # Phase 2+ (enable vision pipeline):
  ros2 launch dual_arm_bringup bringup.launch.py enable_vision:=true

  # Full stack:
  ros2 launch dual_arm_bringup bringup.launch.py \\
    enable_vision:=true \\
    enable_control:=true \\
    enable_orchestration:=true
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    GroupAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg_bringup = FindPackageShare("dual_arm_bringup")

    # -------------------------------------------------------------------------
    # Feature flags (grow as phases complete)
    # -------------------------------------------------------------------------
    enable_vision_arg = DeclareLaunchArgument(
        "enable_vision",
        default_value="false",
        description="[Phase 2] Enable ArUco vision pipeline nodes.",
    )
    enable_control_arg = DeclareLaunchArgument(
        "enable_control",
        default_value="false",
        description="[Phase 3] Enable IK solver and arm motion control nodes.",
    )
    enable_orchestration_arg = DeclareLaunchArgument(
        "enable_orchestration",
        default_value="false",
        description="[Phase 4] Enable task delegator and handoff manager nodes.",
    )

    # World / GUI pass-through
    world_arg = DeclareLaunchArgument(
        "world",
        default_value=PathJoinSubstitution(
            [FindPackageShare("dual_arm_webots"), "worlds", "dual_arm_world.wbt"]
        ),
        description="Webots world file path.",
    )
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Launch Webots with GUI.",
    )

    # -------------------------------------------------------------------------
    # Phase 1 — Webots simulation (always included)
    # -------------------------------------------------------------------------
    webots_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_bringup, "launch", "webots.launch.py"])
        ),
        launch_arguments={
            "world": LaunchConfiguration("world"),
            "gui":   LaunchConfiguration("gui"),
        }.items(),
    )

    # -------------------------------------------------------------------------
    # Phase 2 — Vision pipeline (guarded by enable_vision)
    # Uncomment when dual_arm_vision package is built (Phase 2).
    # -------------------------------------------------------------------------
    # vision_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         PathJoinSubstitution([pkg_bringup, "launch", "vision.launch.py"])
    #     ),
    #     condition=IfCondition(LaunchConfiguration("enable_vision")),
    # )

    # -------------------------------------------------------------------------
    # Phase 3 — Motion control (guarded by enable_control)
    # -------------------------------------------------------------------------
    # motion_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         PathJoinSubstitution([pkg_bringup, "launch", "motion.launch.py"])
    #     ),
    #     condition=IfCondition(LaunchConfiguration("enable_control")),
    # )

    # -------------------------------------------------------------------------
    # Phase 4 — Orchestration
    # -------------------------------------------------------------------------
    # orchestration_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         PathJoinSubstitution([pkg_bringup, "launch", "orchestration.launch.py"])
    #     ),
    #     condition=IfCondition(LaunchConfiguration("enable_orchestration")),
    # )

    return LaunchDescription(
        [
            # Declare args
            enable_vision_arg,
            enable_control_arg,
            enable_orchestration_arg,
            world_arg,
            gui_arg,
            # Phase 1
            LogInfo(msg="[bringup] Starting Phase 1: Webots simulation..."),
            webots_launch,
            # Phase 2+ (uncomment as phases complete)
            # vision_launch,
            # motion_launch,
            # orchestration_launch,
        ]
    )

