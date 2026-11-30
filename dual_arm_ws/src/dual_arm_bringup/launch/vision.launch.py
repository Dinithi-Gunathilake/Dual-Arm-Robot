"""
vision.launch.py
================
Phase 2 Vision Pipeline launch:
  - overhead_camera_driver : WebotsController for overhead_camera_robot
  - overhead_cam_tf        : static TF world -> overhead_camera_optical_frame
  - vision_pipeline_node   : ArUco DICT_4X4_50 detector (C++11)
  - swarm_tracker_node     : 2D KF + TF2 broadcaster @ 30+ Hz (C++11)
"""

import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():

    pkg_description = get_package_share_directory("dual_arm_description")
    cam_xacro = os.path.join(pkg_description, "urdf", "overhead_camera.urdf.xacro")

    urdf_content = subprocess.check_output(
        ["xacro", cam_xacro], stderr=subprocess.PIPE
    ).decode("utf-8")

    cam_urdf_tmp = os.path.join(tempfile.gettempdir(), "dual_arm_overhead_camera.urdf")
    with open(cam_urdf_tmp, "w", encoding="utf-8") as f:
        f.write(urdf_content)

    inject_noise_arg = DeclareLaunchArgument(
        "inject_noise",
        default_value="false",
        description="Enable synthetic Gaussian measurement noise in VisionPipelineNode.",
    )

    overhead_camera_driver = WebotsController(
        robot_name="overhead_camera_robot",
        parameters=[
            {"robot_description": cam_urdf_tmp},
            {"use_sim_time": False},
        ],
    )

    overhead_cam_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="overhead_camera_tf",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "2.5",
            "--roll", "3.141592653589793", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", "world", "--child-frame-id", "overhead_camera_optical_frame",
        ],
        parameters=[{"use_sim_time": False}],
    )

    vision_pipeline_node = Node(
        package="dual_arm_vision",
        executable="vision_pipeline_node",
        name="vision_pipeline_node",
        output="screen",
        parameters=[{
            "image_topic": "/overhead_camera/image_color",
            "detections_topic": "/swarm/detections",
            "debug_image_topic": "/vision/debug_image",
            "world_frame": "world",
            "fx": 760.5,
            "fy": 760.5,
            "cx": 640.0,
            "cy": 360.0,
            "camera_height_m": 2.5,
            "marker_height_m": 0.055,
            "inject_noise": LaunchConfiguration("inject_noise"),
            "noise_stddev_m": 0.003,
            "publish_debug_image": True,
        }],
    )

    swarm_tracker_node = Node(
        package="dual_arm_vision",
        executable="swarm_tracker_node",
        name="swarm_tracker_node",
        output="screen",
        parameters=[{
            "detections_topic": "/swarm/detections",
            "poses_topic": "/swarm/poses",
            "world_frame": "world",
            "publish_rate_hz": 30.0,
            "track_timeout_sec": 1.5,
        }],
    )

    return LaunchDescription([
        inject_noise_arg,
        overhead_camera_driver,
        overhead_cam_tf,
        vision_pipeline_node,
        swarm_tracker_node,
    ])
