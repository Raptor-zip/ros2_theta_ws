#pragma once

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>

namespace theta_viewer
{

class ThetaViewerNode : public rclcpp::Node
{
public:
  explicit ThetaViewerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ThetaViewerNode() override;

private:
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg);
  void rebuildProjectionMapLocked();
  rcl_interfaces::msg::SetParametersResult onParameterEvent(const std::vector<rclcpp::Parameter> & params);

  image_transport::Subscriber image_sub_;
  std::string input_topic_;
  std::string window_name_;

  int output_width_;
  int output_height_;
  double fov_deg_;
  double yaw_deg_;
  double pitch_deg_;
  double roll_deg_;

  cv::Mat map_x_;
  cv::Mat map_y_;
  cv::Size input_size_;
  bool map_ready_{false};
  bool pending_rebuild_{true};

  std::mutex map_mutex_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace theta_viewer
