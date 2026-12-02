// fr3_haptic_controller/HapticController: freedrive that pushes back where the twin's arm is blocked.
//
// Effort interface, 1 kHz. Inputs (from the Isaac Sim twin):
//   ~/error            sensor_msgs/JointState  position = sim arm - real arm (rad) for fr3_joint1..7
//   ~/stiffness_scale  std_msgs/Float64        multiplies k_gains, 0 .. max_scale (transient local)
// Output:
//   ~/status           std_msgs/Float64MultiArray, 20 Hz:
//                      [gain, scale, fresh (0/1), max |error| (rad), max |tau| (N*m), guard (0/1)]
// The spring gain ramps up over ramp_time after activation and fades to 0 (plain freedrive with
// light damping) when the error is older than stale_timeout or larger than max_error.
#pragma once

#include <chrono>
#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "fr3_haptic_controller/haptic_law.hpp"
#include "rclcpp/rclcpp.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace fr3_haptic_controller {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class HapticController : public controller_interface::ControllerInterface {
 public:
  CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;

 private:
  struct ErrorSample {
    Vec7 error{};
    std::chrono::steady_clock::time_point received{};
    bool valid = false;
  };

  std::string prefix_;  // "<arm_prefix><robot_type>_joint"
  HapticParams params_;
  double max_error_ = 0.35;
  double stale_timeout_ = 0.25;
  double ramp_up_rate_ = 2.0;    // gain / s
  double ramp_down_rate_ = 10.0;  // gain / s
  double max_scale_ = 4.0;

  realtime_tools::RealtimeBuffer<ErrorSample> error_buffer_;
  realtime_tools::RealtimeBuffer<double> scale_buffer_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr error_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr scale_sub_;
  std::shared_ptr<rclcpp::Publisher<std_msgs::msg::Float64MultiArray>> status_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>> status_rt_;

  double gain_ = 0.0;
  Vec7 tau_{};
  double since_status_ = 0.0;
};

}  // namespace fr3_haptic_controller
