// =============================================================================
// swarm_tracker_node.cpp (C++11)
// Subscribes to /swarm/detections, runs a per-robot 2D Constant-Velocity
// Kalman Filter, publishes smoothed /swarm/poses at >= 30 Hz, and broadcasts
// TF2 transforms (world -> epuck_<id>).
// =============================================================================

#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "dual_arm_msgs/msg/swarm_pose.hpp"
#include "dual_arm_msgs/msg/swarm_pose_array.hpp"

namespace dual_arm_vision
{

namespace
{
double normalizeAngle(double a)
{
  while (a > M_PI) { a -= 2.0 * M_PI; }
  while (a < -M_PI) { a += 2.0 * M_PI; }
  return a;
}
}  // namespace

struct TrackedRobot
{
  int marker_id;
  std::string robot_name;

  double x;
  double y;
  double vx;
  double vy;
  double z;
  double yaw;

  double p_pos;
  double p_vel;

  rclcpp::Time last_seen;
  rclcpp::Time last_predict;
  bool initialized;
};

class SwarmTrackerNode : public rclcpp::Node
{
public:
  explicit SwarmTrackerNode(const rclcpp::NodeOptions & options)
  : Node("swarm_tracker_node", options)
  {
    detections_topic_ = declare_parameter<std::string>("detections_topic", "/swarm/detections");
    poses_topic_      = declare_parameter<std::string>("poses_topic", "/swarm/poses");
    world_frame_      = declare_parameter<std::string>("world_frame", "world");
    publish_rate_hz_  = declare_parameter<double>("publish_rate_hz", 30.0);
    timeout_sec_      = declare_parameter<double>("track_timeout_sec", 1.5);
    process_noise_q_  = declare_parameter<double>("process_noise_q", 0.05);
    meas_noise_r_     = declare_parameter<double>("measurement_noise_r", 0.002);
    yaw_alpha_        = declare_parameter<double>("yaw_filter_alpha", 0.4);

    detections_sub_ = create_subscription<dual_arm_msgs::msg::SwarmPoseArray>(
      detections_topic_, 10,
      std::bind(&SwarmTrackerNode::onDetections, this, std::placeholders::_1));

    poses_pub_ = create_publisher<dual_arm_msgs::msg::SwarmPoseArray>(poses_topic_, 10);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&SwarmTrackerNode::onTimer, this));

    RCLCPP_INFO(
      get_logger(),
      "SwarmTrackerNode ready (sub=%s, pub=%s @ %.1f Hz)",
      detections_topic_.c_str(), poses_topic_.c_str(), publish_rate_hz_);
  }

private:
  void predictRobot(TrackedRobot & r, const rclcpp::Time & now)
  {
    double dt = (now - r.last_predict).seconds();
    if (dt <= 0.0 || dt > 1.0) {
      r.last_predict = now;
      return;
    }
    r.x += r.vx * dt;
    r.y += r.vy * dt;
    r.p_pos += r.p_vel * dt * dt + process_noise_q_ * dt;
    r.p_vel += process_noise_q_ * dt;
    r.last_predict = now;
  }

  void onDetections(const dual_arm_msgs::msg::SwarmPoseArray::ConstSharedPtr & msg)
  {
    const rclcpp::Time now = this->now();
    for (size_t i = 0; i < msg->poses.size(); ++i) {
      const auto & det = msg->poses[i];
      const double meas_yaw = 2.0 * std::atan2(det.pose.orientation.z, det.pose.orientation.w);

      auto it = tracks_.find(det.marker_id);
      if (it == tracks_.end()) {
        TrackedRobot r;
        r.marker_id = det.marker_id;
        r.robot_name = det.robot_name.empty()
          ? ("epuck_" + std::to_string(det.marker_id))
          : det.robot_name;
        r.x = det.pose.position.x;
        r.y = det.pose.position.y;
        r.z = det.pose.position.z;
        r.vx = 0.0;
        r.vy = 0.0;
        r.yaw = meas_yaw;
        r.p_pos = 0.01;
        r.p_vel = 0.1;
        r.last_seen = now;
        r.last_predict = now;
        r.initialized = true;
        tracks_[det.marker_id] = r;
        continue;
      }

      TrackedRobot & r = it->second;
      double dt = (now - r.last_seen).seconds();
      predictRobot(r, now);

      const double k_pos = r.p_pos / (r.p_pos + meas_noise_r_);
      const double err_x = det.pose.position.x - r.x;
      const double err_y = det.pose.position.y - r.y;

      r.x += k_pos * err_x;
      r.y += k_pos * err_y;
      r.p_pos = (1.0 - k_pos) * r.p_pos;

      if (dt > 1e-3 && dt < 0.5) {
        const double inst_vx = err_x / dt;
        const double inst_vy = err_y / dt;
        const double k_vel = r.p_vel / (r.p_vel + meas_noise_r_ / (dt * dt));
        r.vx += k_vel * (inst_vx - r.vx);
        r.vy += k_vel * (inst_vy - r.vy);
        r.p_vel = (1.0 - k_vel) * r.p_vel;
      }

      const double yaw_err = normalizeAngle(meas_yaw - r.yaw);
      r.yaw = normalizeAngle(r.yaw + yaw_alpha_ * yaw_err);
      r.z = det.pose.position.z;
      r.last_seen = now;
    }
  }

  void onTimer()
  {
    const rclcpp::Time now = this->now();
    dual_arm_msgs::msg::SwarmPoseArray out;
    out.header.stamp = now;
    out.header.frame_id = world_frame_;

    for (auto it = tracks_.begin(); it != tracks_.end(); ++it) {
      TrackedRobot & r = it->second;
      const double age = (now - r.last_seen).seconds();
      if (age > timeout_sec_) {
        continue;
      }

      predictRobot(r, now);

      dual_arm_msgs::msg::SwarmPose sp;
      sp.header = out.header;
      sp.marker_id = r.marker_id;
      sp.robot_name = r.robot_name;
      sp.pose.position.x = r.x;
      sp.pose.position.y = r.y;
      sp.pose.position.z = r.z;

      const double half_yaw = 0.5 * r.yaw;
      sp.pose.orientation.x = 0.0;
      sp.pose.orientation.y = 0.0;
      sp.pose.orientation.z = std::sin(half_yaw);
      sp.pose.orientation.w = std::cos(half_yaw);

      sp.velocity.linear.x = r.vx;
      sp.velocity.linear.y = r.vy;
      sp.confidence = static_cast<float>(std::max(0.0, 1.0 - (age / timeout_sec_)));
      sp.is_tracked = (age < 0.25);

      out.poses.push_back(sp);

      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header = out.header;
      tf_msg.child_frame_id = r.robot_name;
      tf_msg.transform.translation.x = r.x;
      tf_msg.transform.translation.y = r.y;
      tf_msg.transform.translation.z = r.z;
      tf_msg.transform.rotation = sp.pose.orientation;
      tf_broadcaster_->sendTransform(tf_msg);
    }

    poses_pub_->publish(out);
  }

  std::string detections_topic_;
  std::string poses_topic_;
  std::string world_frame_;
  double publish_rate_hz_;
  double timeout_sec_;
  double process_noise_q_;
  double meas_noise_r_;
  double yaw_alpha_;

  std::map<int, TrackedRobot> tracks_;

  rclcpp::Subscription<dual_arm_msgs::msg::SwarmPoseArray>::SharedPtr detections_sub_;
  rclcpp::Publisher<dual_arm_msgs::msg::SwarmPoseArray>::SharedPtr poses_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dual_arm_vision

RCLCPP_COMPONENTS_REGISTER_NODE(dual_arm_vision::SwarmTrackerNode)

