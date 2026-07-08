#ifndef JUANJO_ACKERMANN_CONTROLLER__JUANJO_ACKERMANN_CONTROLLER_HPP_
#define JUANJO_ACKERMANN_CONTROLLER__JUANJO_ACKERMANN_CONTROLLER_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace juanjo_ackermann_controller
{

class JuanjoAckermannController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void reference_callback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void publish_odometry(const rclcpp::Time & time, double linear, double angular);

  std::vector<std::string> steering_joints_;
  std::vector<std::string> traction_joints_;

  double wheelbase_{0.251};
  double wheel_radius_{0.052};
  double max_steering_angle_{0.7};
  double max_wheel_velocity_{30.0};
  double reference_timeout_{1.0};
  double publish_rate_{50.0};
  bool enable_odom_tf_{true};
  std::string odom_frame_id_{"odom"};
  std::string base_frame_id_{"base_link"};
  std::vector<double> pose_covariance_diagonal_{0.001, 0.001, 0.001, 0.001, 0.001, 0.010};
  std::vector<double> twist_covariance_diagonal_{0.001, 0.001, 0.001, 0.001, 0.001, 0.010};

  double x_{0.0};
  double y_{0.0};
  double heading_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};

  std::mutex command_mutex_;
  double linear_velocity_{0.0};
  double angular_velocity_{0.0};
  rclcpp::Time last_reference_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr reference_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace juanjo_ackermann_controller

#endif  // JUANJO_ACKERMANN_CONTROLLER__JUANJO_ACKERMANN_CONTROLLER_HPP_
