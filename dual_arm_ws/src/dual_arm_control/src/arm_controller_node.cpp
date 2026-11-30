// =============================================================================
// arm_controller_node.cpp (C++11)
// Exposes TrackTarget action server and Cartesian streaming subscriber for one
// UR5e arm, solving Jacobian IK and forwarding trajectories to ros2_control's
// joint_trajectory_controller.
// =============================================================================

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>

#include "dual_arm_msgs/action/track_target.hpp"
#include "dual_arm_control/ur5e_kinematics.hpp"

namespace dual_arm_control
{

class ArmControllerNode : public rclcpp::Node
{
public:
  using TrackTarget = dual_arm_msgs::action::TrackTarget;
  using GoalHandleTrack = rclcpp_action::ServerGoalHandle<TrackTarget>;
  using FollowJointTraj = control_msgs::action::FollowJointTrajectory;

  ArmControllerNode()
  : Node("arm_controller_node"),
    has_joint_state_(false)
  {
    base_x_   = declare_parameter<double>("base_x", -1.05);
    base_y_   = declare_parameter<double>("base_y", 0.0);
    base_z_   = declare_parameter<double>("base_z", 0.0);
    base_yaw_ = declare_parameter<double>("base_yaw", 0.0);
    default_duration_sec_ = declare_parameter<double>("default_duration_sec", 1.5);
    position_only_ik_     = declare_parameter<bool>("position_only_ik", true);

    joint_names_ = {
      "shoulder_pan_joint",
      "shoulder_lift_joint",
      "elbow_joint",
      "wrist_1_joint",
      "wrist_2_joint",
      "wrist_3_joint"
    };

    q_current_ << 0.0, -1.5708, 1.5708, -1.5708, 0.0, 0.0;

    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10,
      std::bind(&ArmControllerNode::onJointState, this, std::placeholders::_1));

    cartesian_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "cartesian_goal", 10,
      std::bind(&ArmControllerNode::onCartesianGoal, this, std::placeholders::_1));

    traj_client_ = rclcpp_action::create_client<FollowJointTraj>(
      this, "joint_trajectory_controller/follow_joint_trajectory");

    track_server_ = rclcpp_action::create_server<TrackTarget>(
      this, "track_target",
      std::bind(&ArmControllerNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&ArmControllerNode::handleCancel, this, std::placeholders::_1),
      std::bind(&ArmControllerNode::handleAccepted, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "ArmControllerNode ready (ns=%s, base=[%.2f, %.2f, %.2f], yaw=%.2f)",
      get_namespace(), base_x_, base_y_, base_z_, base_yaw_);
  }

private:
  void onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr & msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (size_t i = 0; i < msg->name.size(); ++i) {
      for (size_t j = 0; j < joint_names_.size(); ++j) {
        if (msg->name[i] == joint_names_[j] && i < msg->position.size()) {
          q_current_(static_cast<int>(j)) = msg->position[i];
        }
      }
    }
    has_joint_state_ = true;
  }

  Eigen::Isometry3d worldPoseToBase(const geometry_msgs::msg::Pose & p) const
  {
    Eigen::Isometry3d T_world_target = Eigen::Isometry3d::Identity();
    T_world_target.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    if (q.norm() > 1e-6) {
      q.normalize();
      T_world_target.linear() = q.toRotationMatrix();
    }

    Eigen::Isometry3d T_world_base =
      UR5eKinematics::makeTransform(base_x_, base_y_, base_z_, 0.0, 0.0, base_yaw_);

    return T_world_base.inverse() * T_world_target;
  }

  bool dispatchTrajectory(const UR5eKinematics::Vector6d & q_goal, double duration_sec)
  {
    if (!traj_client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_WARN(get_logger(), "FollowJointTrajectory action server unavailable");
      return false;
    }

    FollowJointTraj::Goal goal_msg;
    goal_msg.trajectory.joint_names = joint_names_;

    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions.resize(6);
    for (int i = 0; i < 6; ++i) {
      pt.positions[i] = q_goal(i);
    }
    const double dur = std::max(0.2, duration_sec);
    pt.time_from_start = rclcpp::Duration::from_seconds(dur);
    goal_msg.trajectory.points.push_back(pt);

    traj_client_->async_send_goal(goal_msg);
    return true;
  }

  void onCartesianGoal(const geometry_msgs::msg::PoseStamped::ConstSharedPtr & msg)
  {
    UR5eKinematics::Vector6d q_seed;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      q_seed = q_current_;
    }

    const Eigen::Isometry3d target_base = worldPoseToBase(msg->pose);
    UR5eKinematics::Vector6d q_sol;
    double err = 0.0;
    UR5eKinematics::solveIK(
      target_base, q_seed, q_sol, err, 120, 1e-3, 1e-2, 0.05, position_only_ik_);
    dispatchTrajectory(q_sol, 0.4);
  }

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const TrackTarget::Goal> goal)
  {
    RCLCPP_INFO(
      get_logger(),
      "TrackTarget goal: world (%.3f, %.3f, %.3f)",
      goal->target_pose.position.x,
      goal->target_pose.position.y,
      goal->target_pose.position.z);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleTrack>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleTrack> goal_handle)
  {
    std::thread(std::bind(&ArmControllerNode::executeGoal, this, goal_handle)).detach();
  }

  void executeGoal(const std::shared_ptr<GoalHandleTrack> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<TrackTarget::Feedback>();
    auto result = std::make_shared<TrackTarget::Result>();

    UR5eKinematics::Vector6d q_seed;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      q_seed = q_current_;
    }

    const Eigen::Isometry3d target_base = worldPoseToBase(goal->target_pose);
    UR5eKinematics::Vector6d q_sol;
    double ik_err = 0.0;
    const bool converged = UR5eKinematics::solveIK(
      target_base, q_seed, q_sol, ik_err, 200, 1e-3, 1e-2, 0.05, position_only_ik_);

    if (!converged) {
      RCLCPP_WARN(
        get_logger(),
        "IK did not fully converge (pos err = %.4f m); executing closest reachable pose",
        ik_err);
    }

    const double dur = (goal->duration_sec > 0.05f)
      ? static_cast<double>(goal->duration_sec)
      : default_duration_sec_;

    if (!dispatchTrajectory(q_sol, dur)) {
      result->success = false;
      result->message = "FollowJointTrajectory action server unavailable";
      result->final_position_error_m = ik_err;
      goal_handle->abort(result);
      return;
    }

    const int steps = 10;
    for (int s = 1; s <= steps; ++s) {
      if (goal_handle->is_canceling()) {
        result->success = false;
        result->message = "Canceled";
        result->final_position_error_m = ik_err;
        goal_handle->canceled(result);
        return;
      }
      feedback->progress = static_cast<float>(s) / static_cast<float>(steps);
      feedback->current_position_error_m = ik_err * (1.0 - feedback->progress);
      goal_handle->publish_feedback(feedback);
      std::this_thread::sleep_for(
        std::chrono::duration<double>(dur / static_cast<double>(steps)));
    }

    result->success = converged;
    result->message = converged ? "Target reached" : "Closest reachable pose executed";
    result->final_position_error_m = ik_err;
    goal_handle->succeed(result);
  }

  double base_x_;
  double base_y_;
  double base_z_;
  double base_yaw_;
  double default_duration_sec_;
  bool position_only_ik_;

  std::vector<std::string> joint_names_;
  std::mutex state_mutex_;
  UR5eKinematics::Vector6d q_current_;
  bool has_joint_state_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr cartesian_sub_;
  rclcpp_action::Client<FollowJointTraj>::SharedPtr traj_client_;
  rclcpp_action::Server<TrackTarget>::SharedPtr track_server_;
};

}  // namespace dual_arm_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dual_arm_control::ArmControllerNode>());
  rclcpp::shutdown();
  return 0;
}

