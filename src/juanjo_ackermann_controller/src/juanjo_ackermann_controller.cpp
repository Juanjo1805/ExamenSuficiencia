#include "juanjo_ackermann_controller/juanjo_ackermann_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace juanjo_ackermann_controller
{

controller_interface::CallbackReturn JuanjoAckermannController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>(
      "steering_joints_names",
      {"front_left_steering_joint", "front_right_steering_joint"});
    auto_declare<std::vector<std::string>>(
      "traction_joints_names",
      {"rear_left_wheel_joint", "rear_right_wheel_joint"});
    auto_declare<double>("wheelbase", wheelbase_);
    auto_declare<double>("traction_track_width", 0.238);
    auto_declare<double>("steering_track_width", 0.238);
    auto_declare<double>("traction_wheels_radius", wheel_radius_);
    auto_declare<double>("max_steering_angle", max_steering_angle_);
    auto_declare<double>("max_wheel_velocity", max_wheel_velocity_);
    auto_declare<bool>("open_loop", false);
    auto_declare<double>("reference_timeout", reference_timeout_);
    auto_declare<std::string>("odom_frame_id", "odom");
    auto_declare<std::string>("base_frame_id", "base_link");
    auto_declare<bool>("enable_odom_tf", true);
    auto_declare<double>("publish_rate", 50.0);
    auto_declare<int>("velocity_rolling_window_size", 10);
    auto_declare<std::vector<double>>(
      "pose_covariance_diagonal",
      {0.001, 0.001, 0.001, 0.001, 0.001, 0.010});
    auto_declare<std::vector<double>>(
      "twist_covariance_diagonal",
      {0.001, 0.001, 0.001, 0.001, 0.001, 0.010});
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception during controller init: %s\n", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
JuanjoAckermannController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto & joint : steering_joints_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
  }
  for (const auto & joint : traction_joints_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }

  return config;
}

controller_interface::InterfaceConfiguration
JuanjoAckermannController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::NONE;
  return config;
}

controller_interface::CallbackReturn JuanjoAckermannController::on_configure(
  const rclcpp_lifecycle::State &)
{
  steering_joints_ = get_node()->get_parameter("steering_joints_names").as_string_array();
  traction_joints_ = get_node()->get_parameter("traction_joints_names").as_string_array();
  wheelbase_ = get_node()->get_parameter("wheelbase").as_double();
  wheel_radius_ = get_node()->get_parameter("traction_wheels_radius").as_double();
  max_steering_angle_ = get_node()->get_parameter("max_steering_angle").as_double();
  max_wheel_velocity_ = get_node()->get_parameter("max_wheel_velocity").as_double();
  reference_timeout_ = get_node()->get_parameter("reference_timeout").as_double();

  if (steering_joints_.empty() || traction_joints_.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Steering and traction joint lists cannot be empty.");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (wheelbase_ <= 0.0 || wheel_radius_ <= 0.0) {
    RCLCPP_ERROR(get_node()->get_logger(), "wheelbase and traction_wheels_radius must be positive.");
    return controller_interface::CallbackReturn::ERROR;
  }

  reference_sub_ = get_node()->create_subscription<geometry_msgs::msg::TwistStamped>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    std::bind(&JuanjoAckermannController::reference_callback, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Juanjo Ackermann controller configured: %zu steering joints, %zu traction joints.",
    steering_joints_.size(), traction_joints_.size());

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JuanjoAckermannController::on_activate(
  const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  linear_velocity_ = 0.0;
  angular_velocity_ = 0.0;
  last_reference_time_ = get_node()->now();

  for (auto & command_interface : command_interfaces_) {
    (void)command_interface.set_value(0.0);
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JuanjoAckermannController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (auto & command_interface : command_interfaces_) {
    (void)command_interface.set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

void JuanjoAckermannController::reference_callback(
  const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  linear_velocity_ = msg->twist.linear.x;
  angular_velocity_ = msg->twist.angular.z;
  last_reference_time_ = get_node()->now();
}

controller_interface::return_type JuanjoAckermannController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  double linear = 0.0;
  double angular = 0.0;

  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    const double age = (time - last_reference_time_).seconds();
    if (age <= reference_timeout_) {
      linear = linear_velocity_;
      angular = angular_velocity_;
    }
  }

  double steering = 0.0;
  if (std::abs(linear) > 1e-4 && std::abs(angular) > 1e-4) {
    steering = std::atan(wheelbase_ * angular / linear);
  }
  steering = std::clamp(steering, -max_steering_angle_, max_steering_angle_);

  const double wheel_velocity = std::clamp(
    linear / wheel_radius_, -max_wheel_velocity_, max_wheel_velocity_);

  const auto steering_count = steering_joints_.size();
  for (std::size_t i = 0; i < command_interfaces_.size(); ++i) {
    if (i < steering_count) {
      (void)command_interfaces_[i].set_value(steering);
    } else {
      (void)command_interfaces_[i].set_value(wheel_velocity);
    }
  }

  return controller_interface::return_type::OK;
}

}  // namespace juanjo_ackermann_controller

PLUGINLIB_EXPORT_CLASS(
  juanjo_ackermann_controller::JuanjoAckermannController,
  controller_interface::ControllerInterface)
