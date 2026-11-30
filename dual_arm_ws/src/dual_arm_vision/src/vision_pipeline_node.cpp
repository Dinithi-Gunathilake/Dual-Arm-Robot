// =============================================================================
// vision_pipeline_node.cpp (C++11)
// Detects DICT_4X4_50 ArUco markers from the overhead camera and projects
// their 2D pixel centers + orientation onto the workspace plane (world frame).
// =============================================================================

#include <cmath>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <cv_bridge/cv_bridge.hpp>

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "dual_arm_msgs/msg/swarm_pose.hpp"
#include "dual_arm_msgs/msg/swarm_pose_array.hpp"

namespace dual_arm_vision
{

class VisionPipelineNode : public rclcpp::Node
{
public:
  explicit VisionPipelineNode(const rclcpp::NodeOptions & options)
  : Node("vision_pipeline_node", options),
    rng_(std::random_device{}()),
    noise_dist_(0.0, 1.0)
  {
    image_topic_      = declare_parameter<std::string>("image_topic", "/overhead_camera/image_color");
    detections_topic_ = declare_parameter<std::string>("detections_topic", "/swarm/detections");
    debug_topic_      = declare_parameter<std::string>("debug_image_topic", "/vision/debug_image");
    world_frame_      = declare_parameter<std::string>("world_frame", "world");

    fx_ = declare_parameter<double>("fx", 760.5);
    fy_ = declare_parameter<double>("fy", 760.5);
    cx_ = declare_parameter<double>("cx", 640.0);
    cy_ = declare_parameter<double>("cy", 360.0);
    camera_height_m_ = declare_parameter<double>("camera_height_m", 2.5);
    marker_height_m_ = declare_parameter<double>("marker_height_m", 0.055);

    inject_noise_   = declare_parameter<bool>("inject_noise", false);
    noise_stddev_m_ = declare_parameter<double>("noise_stddev_m", 0.003);
    publish_debug_  = declare_parameter<bool>("publish_debug_image", true);

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    detector_params_ = cv::aruco::DetectorParameters();
    detector_ = cv::aruco::ArucoDetector(dictionary_, detector_params_);
#else
    dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    detector_params_ = cv::aruco::DetectorParameters::create();
#endif

    auto sensor_qos = rclcpp::SensorDataQoS();
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, sensor_qos,
      std::bind(&VisionPipelineNode::onImage, this, std::placeholders::_1));

    detections_pub_ = create_publisher<dual_arm_msgs::msg::SwarmPoseArray>(
      detections_topic_, 10);

    if (publish_debug_) {
      debug_pub_ = create_publisher<sensor_msgs::msg::Image>(debug_topic_, 2);
    }

    RCLCPP_INFO(
      get_logger(),
      "VisionPipelineNode ready (sub=%s, pub=%s, fx=%.1f, height=%.2fm)",
      image_topic_.c_str(), detections_topic_.c_str(), fx_, camera_height_m_);
  }

private:
  void onImage(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "cv_bridge error: %s", e.what());
      return;
    }

    const cv::Mat & frame = cv_ptr->image;
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f> > corners;

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    detector_.detectMarkers(frame, corners, ids);
#else
    cv::aruco::detectMarkers(frame, dictionary_, corners, ids, detector_params_);
#endif

    dual_arm_msgs::msg::SwarmPoseArray out_msg;
    out_msg.header.stamp = msg->header.stamp;
    out_msg.header.frame_id = world_frame_;

    const double dz = camera_height_m_ - marker_height_m_;
    const double stddev = inject_noise_ ? noise_stddev_m_ : 0.0;

    for (size_t i = 0; i < ids.size(); ++i) {
      const std::vector<cv::Point2f> & c = corners[i];
      if (c.size() != 4) {
        continue;
      }

      cv::Point2f center(0.0f, 0.0f);
      for (size_t k = 0; k < 4; ++k) {
        center.x += c[k].x;
        center.y += c[k].y;
      }
      center.x *= 0.25f;
      center.y *= 0.25f;

      double x_w = ((static_cast<double>(center.x) - cx_) / fx_) * dz;
      double y_w = -((static_cast<double>(center.y) - cy_) / fy_) * dz;

      if (stddev > 0.0) {
        x_w += stddev * noise_dist_(rng_);
        y_w += stddev * noise_dist_(rng_);
      }

      const double dx_px = static_cast<double>(c[1].x - c[0].x);
      const double dy_px = -static_cast<double>(c[1].y - c[0].y);
      const double yaw = std::atan2(dy_px, dx_px);

      dual_arm_msgs::msg::SwarmPose sp;
      sp.header = out_msg.header;
      sp.marker_id = ids[i];
      sp.robot_name = "epuck_" + std::to_string(ids[i]);
      sp.pose.position.x = x_w;
      sp.pose.position.y = y_w;
      sp.pose.position.z = marker_height_m_;

      const double half_yaw = 0.5 * yaw;
      sp.pose.orientation.x = 0.0;
      sp.pose.orientation.y = 0.0;
      sp.pose.orientation.z = std::sin(half_yaw);
      sp.pose.orientation.w = std::cos(half_yaw);

      sp.confidence = 1.0f;
      sp.is_tracked = true;
      out_msg.poses.push_back(sp);
    }

    detections_pub_->publish(out_msg);

    if (publish_debug_ && debug_pub_ && debug_pub_->get_subscription_count() > 0) {
      cv::Mat annotated = frame.clone();
      if (!ids.empty()) {
        cv::aruco::drawDetectedMarkers(annotated, corners, ids);
        for (size_t i = 0; i < out_msg.poses.size(); ++i) {
          const auto & p = out_msg.poses[i];
          std::ostringstream oss;
          oss.precision(2);
          oss << std::fixed << p.robot_name << " (" << p.pose.position.x << "," << p.pose.position.y << ")";
          cv::putText(
            annotated, oss.str(),
            cv::Point(static_cast<int>(corners[i][0].x), static_cast<int>(corners[i][0].y) - 8),
            cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 255, 0), 1);
        }
      }
      auto dbg_msg = cv_bridge::CvImage(msg->header, sensor_msgs::image_encodings::BGR8, annotated).toImageMsg();
      debug_pub_->publish(*dbg_msg);
    }
  }

  std::string image_topic_;
  std::string detections_topic_;
  std::string debug_topic_;
  std::string world_frame_;

  double fx_;
  double fy_;
  double cx_;
  double cy_;
  double camera_height_m_;
  double marker_height_m_;

  bool inject_noise_;
  double noise_stddev_m_;
  bool publish_debug_;

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  cv::aruco::Dictionary dictionary_;
  cv::aruco::DetectorParameters detector_params_;
  cv::aruco::ArucoDetector detector_;
#else
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
#endif

  std::mt19937 rng_;
  std::normal_distribution<double> noise_dist_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<dual_arm_msgs::msg::SwarmPoseArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

}  // namespace dual_arm_vision

RCLCPP_COMPONENTS_REGISTER_NODE(dual_arm_vision::VisionPipelineNode)

