#include "theta_viewer/theta_viewer_node.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace theta_viewer
{
namespace
{
constexpr double kDegToRad = M_PI / 180.0;

cv::Matx33d rotationX(double angle)
{
  const double s = std::sin(angle);
  const double c = std::cos(angle);
  return cv::Matx33d(
    1, 0, 0,
    0, c, -s,
    0, s, c);
}

cv::Matx33d rotationY(double angle)
{
  const double s = std::sin(angle);
  const double c = std::cos(angle);
  return cv::Matx33d(
    c, 0, s,
    0, 1, 0,
    -s, 0, c);
}

cv::Matx33d rotationZ(double angle)
{
  const double s = std::sin(angle);
  const double c = std::cos(angle);
  return cv::Matx33d(
    c, -s, 0,
    s, c, 0,
    0, 0, 1);
}

}  // namespace

ThetaViewerNode::ThetaViewerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("theta_viewer", options)
{
  input_topic_ = this->declare_parameter<std::string>("input_topic", "/image_raw");
  window_name_ = this->declare_parameter<std::string>("window_name", "theta_viewer");
  output_width_ = this->declare_parameter<int>("output_width", 1280);
  output_height_ = this->declare_parameter<int>("output_height", 720);
  fov_deg_ = this->declare_parameter<double>("fov_deg", 90.0);
  yaw_deg_ = this->declare_parameter<double>("yaw_deg", 0.0);
  pitch_deg_ = this->declare_parameter<double>("pitch_deg", 0.0);
  roll_deg_ = this->declare_parameter<double>("roll_deg", 0.0);

  auto qos = rclcpp::QoS(rclcpp::SensorDataQoS());
  image_sub_ = image_transport::create_subscription(
    this, input_topic_,
    std::bind(&ThetaViewerNode::imageCallback, this, std::placeholders::_1),
    "raw", qos.get_rmw_qos_profile());

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&ThetaViewerNode::onParameterEvent, this, std::placeholders::_1));

  cv::namedWindow(window_name_, cv::WINDOW_AUTOSIZE);
  RCLCPP_INFO(get_logger(), "theta_viewer ready. Subscribed to %s", input_topic_.c_str());
}

ThetaViewerNode::~ThetaViewerNode()
{
  cv::destroyWindow(window_name_);
}

void ThetaViewerNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
{
  cv::Mat bgr_image;
  try {
    auto cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    bgr_image = cv_ptr->image;
  } catch (const cv_bridge::Exception & ex) {
    RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", ex.what());
    return;
  }

  {
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (bgr_image.size() != input_size_ || pending_rebuild_) {
      input_size_ = bgr_image.size();
      rebuildProjectionMapLocked();
    }

    if (!map_ready_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 2000, "Projection map not ready yet");
      return;
    }

    cv::Mat output;
    cv::remap(bgr_image, output, map_x_, map_y_, cv::INTER_LINEAR, cv::BORDER_WRAP);
    cv::imshow(window_name_, output);
  }

  cv::waitKey(1);
}

void ThetaViewerNode::rebuildProjectionMapLocked()
{
  if (input_size_.width <= 0 || input_size_.height <= 0) {
    RCLCPP_WARN(get_logger(), "Cannot build projection map: input size unknown");
    map_ready_ = false;
    return;
  }
  if (output_width_ <= 0 || output_height_ <= 0) {
    RCLCPP_WARN(get_logger(), "Invalid output resolution: %dx%d", output_width_, output_height_);
    map_ready_ = false;
    return;
  }

  map_x_.create(output_height_, output_width_, CV_32FC1);
  map_y_.create(output_height_, output_width_, CV_32FC1);

  const double fov_rad = std::clamp(fov_deg_, 1.0, 179.0) * kDegToRad;
  const double fx = (static_cast<double>(output_width_) / 2.0) / std::tan(fov_rad / 2.0);
  const double fy = fx;

  const cv::Matx33d rot = rotationZ(yaw_deg_ * kDegToRad) *
    rotationY(pitch_deg_ * kDegToRad) *
    rotationX(roll_deg_ * kDegToRad);

  for (int y = 0; y < output_height_; ++y) {
    for (int x = 0; x < output_width_; ++x) {
      const double rx = (static_cast<double>(x) - output_width_ / 2.0) / fx;
      const double ry = (static_cast<double>(y) - output_height_ / 2.0) / fy;
      cv::Vec3d dir(rx, ry, 1.0);
      dir = cv::normalize(dir);
      cv::Vec3d rotated = rot * dir;

      double theta = std::atan2(rotated[1], rotated[0]);  // longitude
      double phi = std::asin(std::clamp(rotated[2], -1.0, 1.0));  // latitude

      double u = (theta + M_PI) / (2.0 * M_PI) * static_cast<double>(input_size_.width);
      double v = (M_PI / 2.0 - phi) / M_PI * static_cast<double>(input_size_.height);

      if (u < 0.0) {
        u += input_size_.width;
      } else if (u >= input_size_.width) {
        u = std::fmod(u, static_cast<double>(input_size_.width));
      }
      v = std::clamp(v, 0.0, static_cast<double>(input_size_.height - 1));

      map_x_.at<float>(y, x) = static_cast<float>(u);
      map_y_.at<float>(y, x) = static_cast<float>(v);
    }
  }

  map_ready_ = true;
  pending_rebuild_ = false;
  RCLCPP_INFO(get_logger(), "Projection map rebuilt (input %dx%d -> output %dx%d)",
    input_size_.width, input_size_.height, output_width_, output_height_);
}

rcl_interfaces::msg::SetParametersResult ThetaViewerNode::onParameterEvent(
  const std::vector<rclcpp::Parameter> & params)
{
  auto result = rcl_interfaces::msg::SetParametersResult();
  result.successful = true;

  for (const auto & param : params) {
    if (param.get_name() == "fov_deg") {
      double value = param.as_double();
      if (value <= 0.0 || value >= 180.0) {
        result.successful = false;
        result.reason = "fov_deg must be within (0, 180)";
        return result;
      }
      fov_deg_ = value;
      pending_rebuild_ = true;
    } else if (param.get_name() == "yaw_deg") {
      yaw_deg_ = param.as_double();
      pending_rebuild_ = true;
    } else if (param.get_name() == "pitch_deg") {
      pitch_deg_ = param.as_double();
      pending_rebuild_ = true;
    } else if (param.get_name() == "roll_deg") {
      roll_deg_ = param.as_double();
      pending_rebuild_ = true;
    } else if (param.get_name() == "output_width") {
      int value = param.as_int();
      if (value <= 0) {
        result.successful = false;
        result.reason = "output_width must be > 0";
        return result;
      }
      output_width_ = value;
      pending_rebuild_ = true;
    } else if (param.get_name() == "output_height") {
      int value = param.as_int();
      if (value <= 0) {
        result.successful = false;
        result.reason = "output_height must be > 0";
        return result;
      }
      output_height_ = value;
      pending_rebuild_ = true;
    } else if (param.get_name() == "input_topic") {
      std::string new_topic = param.as_string();
      if (new_topic != input_topic_) {
        input_topic_ = new_topic;
        auto qos = rclcpp::QoS(rclcpp::SensorDataQoS());
        image_sub_.shutdown();
        image_sub_ = image_transport::create_subscription(
          this, input_topic_,
          std::bind(&ThetaViewerNode::imageCallback, this, std::placeholders::_1),
          "raw", qos.get_rmw_qos_profile());
        RCLCPP_INFO(get_logger(), "Resubscribed to %s", input_topic_.c_str());
      }
    }
  }

  return result;
}

}  // namespace theta_viewer

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions();
  auto node = std::make_shared<theta_viewer::ThetaViewerNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
