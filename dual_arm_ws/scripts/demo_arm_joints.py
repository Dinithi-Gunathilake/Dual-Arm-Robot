#!/usr/bin/env python3
"""
demo_arm_joints.py
==================
Demonstrates the range of motion of every joint on both UR5e arms
(shoulder_pan 360 deg, shoulder_lift, elbow, wrist_1, wrist_2 360 deg, wrist_3 360 deg).

Usage (while Webots + controllers are running):
  python3 scripts/demo_arm_joints.py           # demos Arm A, then Arm B
  python3 scripts/demo_arm_joints.py arm_a     # demos Arm A only
  python3 scripts/demo_arm_joints.py arm_b     # demos Arm B only
"""

import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Safe raised neutral pose so 360 deg base/wrist sweeps clear the bed
SAFE_POSE = [0.0, -1.2, 1.2, -1.2, 0.0, 0.0]


class ArmJointDemo(Node):
    def __init__(self):
        super().__init__("arm_joint_demo")

    def move_arm(self, arm_ns: str, waypoints: list, label: str):
        client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{arm_ns}/joint_trajectory_controller/follow_joint_trajectory",
        )
        if not client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(f"/{arm_ns} trajectory controller not available!")
            return False

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES

        for positions, t_sec in waypoints:
            pt = JointTrajectoryPoint()
            pt.positions = [float(p) for p in positions]
            sec = int(t_sec)
            nsec = int((t_sec - sec) * 1e9)
            pt.time_from_start = Duration(sec=sec, nanosec=nsec)
            goal.trajectory.points.append(pt)

        self.get_logger().info(f"[{arm_ns}] {label}")
        send_future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"[{arm_ns}] Goal rejected for {label}")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def demo_single_arm(self, arm_ns: str):
        print(f"\n=== Demonstrating all 6 joints on {arm_ns} ===")

        # 0. Move to safe raised pose
        self.move_arm(arm_ns, [(SAFE_POSE, 1.5)], "Moving to safe raised pose")

        # 1. Base rotation (shoulder_pan_joint): 0 -> +180 -> -180 -> 0 (full 360 deg sweep)
        p1 = list(SAFE_POSE); p1[0] = math.pi
        p2 = list(SAFE_POSE); p2[0] = -math.pi
        self.move_arm(
            arm_ns,
            [(p1, 2.0), (p2, 5.5), (SAFE_POSE, 7.5)],
            "1/6 shoulder_pan_joint (base 360 deg sweep)",
        )

        # 2. Shoulder lift (pitch up/forward)
        p_up = list(SAFE_POSE); p_up[1] = -1.8
        p_dn = list(SAFE_POSE); p_dn[1] = -0.6
        self.move_arm(
            arm_ns,
            [(p_up, 1.2), (p_dn, 2.6), (SAFE_POSE, 3.8)],
            "2/6 shoulder_lift_joint (pitch sweep)",
        )

        # 3. Elbow joint
        p_e1 = list(SAFE_POSE); p_e1[2] = 0.4
        p_e2 = list(SAFE_POSE); p_e2[2] = 2.0
        self.move_arm(
            arm_ns,
            [(p_e1, 1.2), (p_e2, 2.6), (SAFE_POSE, 3.8)],
            "3/6 elbow_joint (flex/extend)",
        )

        # 4. Wrist 1 (360 deg sweep)
        w1_a = list(SAFE_POSE); w1_a[3] = SAFE_POSE[3] + math.pi
        w1_b = list(SAFE_POSE); w1_b[3] = SAFE_POSE[3] - math.pi
        self.move_arm(
            arm_ns,
            [(w1_a, 1.5), (w1_b, 4.0), (SAFE_POSE, 5.5)],
            "4/6 wrist_1_joint (360 deg sweep)",
        )

        # 5. Wrist 2 (360 deg sweep)
        w2_a = list(SAFE_POSE); w2_a[4] = math.pi
        w2_b = list(SAFE_POSE); w2_b[4] = -math.pi
        self.move_arm(
            arm_ns,
            [(w2_a, 1.5), (w2_b, 4.0), (SAFE_POSE, 5.5)],
            "5/6 wrist_2_joint (360 deg sweep)",
        )

        # 6. Wrist 3 (tool flange / camera 360 deg roll)
        w3_a = list(SAFE_POSE); w3_a[5] = math.pi
        w3_b = list(SAFE_POSE); w3_b[5] = -math.pi
        self.move_arm(
            arm_ns,
            [(w3_a, 1.5), (w3_b, 4.0), (SAFE_POSE, 5.5)],
            "6/6 wrist_3_joint (camera flange 360 deg roll)",
        )

        print(f"=== {arm_ns} demonstration complete ===")


def main():
    rclpy.init()
    node = ArmJointDemo()
    arms = [sys.argv[1]] if len(sys.argv) > 1 else ["arm_a", "arm_b"]
    try:
        for arm in arms:
            node.demo_single_arm(arm)
            time.sleep(0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

