#ifndef JUANJO_ACKERMANN_CONTROLLER__JUANJO_ACKERMANN_CONTROLLER_HPP_
#define JUANJO_ACKERMANN_CONTROLLER__JUANJO_ACKERMANN_CONTROLLER_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/subscription.hpp"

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

  std::vector<std::string> steering_joints_;
  std::vector<std::string> traction_joints_;

  double wheelbase_{0.251};
  double wheel_radius_{0.052};
  double max_steering_angle_{0.7};
  double max_wheel_velocity_{30.0};
  double reference_timeout_{1.0};

  std::mutex command_mutex_;
  double linear_velocity_{0.0};
  double angular_velocity_{0.0};
  rclcpp::Time last_reference_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr reference_sub_;
};

}  // namespace juanjo_ackermann_controller

#endif  // JUANJO_ACKERMANN_CONTROLLER__JUANJO_ACKERMANN_CONTROLLER_HPP_
