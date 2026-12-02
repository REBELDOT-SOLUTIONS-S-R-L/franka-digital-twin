#include "fr3_haptic_controller/haptic_controller.hpp"

#include <algorithm>
#include <unordered_map>

namespace fr3_haptic_controller {

namespace {
Vec7 to_vec7(const std::vector<double>& v) {
  Vec7 out{};
  std::copy_n(v.begin(), kJoints, out.begin());
  return out;
}
}  // namespace

CallbackReturn HapticController::on_init() {
  try {
    auto_declare<std::string>("robot_type", "fr3");
    auto_declare<std::string>("arm_prefix", "");
    // Low by default: a soft wall. The twin's stiffness slider scales these (stiffness_scale).
    auto_declare<std::vector<double>>("k_gains", {100.0, 100.0, 100.0, 100.0, 40.0, 25.0, 10.0});
    auto_declare<std::vector<double>>("d_gains", {3.0, 3.0, 3.0, 3.0, 1.0, 1.0, 0.5});
    auto_declare<std::vector<double>>("max_torque", {20.0, 20.0, 20.0, 20.0, 8.0, 8.0, 5.0});
    auto_declare<double>("deadband", 0.01);
    auto_declare<double>("max_torque_rate", 300.0);
    auto_declare<double>("max_error", 0.35);
    auto_declare<double>("stale_timeout", 0.25);
    auto_declare<double>("ramp_time", 0.5);
    auto_declare<double>("max_scale", 4.0);
  } catch (const std::exception& e) {
    fprintf(stderr, "fr3_haptic_controller: %s\n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration HapticController::command_interface_configuration()
    const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (std::size_t i = 1; i <= kJoints; ++i) {
    config.names.push_back(prefix_ + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration HapticController::state_interface_configuration()
    const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (std::size_t i = 1; i <= kJoints; ++i) {
    config.names.push_back(prefix_ + std::to_string(i) + "/velocity");
  }
  return config;
}

CallbackReturn HapticController::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  auto node = get_node();
  const auto arm_prefix = node->get_parameter("arm_prefix").as_string();
  prefix_ = (arm_prefix.empty() ? "" : arm_prefix + "_") +
            node->get_parameter("robot_type").as_string() + "_joint";
  for (const char* name : {"k_gains", "d_gains", "max_torque"}) {
    if (node->get_parameter(name).as_double_array().size() != kJoints) {
      RCLCPP_FATAL(node->get_logger(), "%s must have %zu values", name, kJoints);
      return CallbackReturn::FAILURE;
    }
  }
  params_.k = to_vec7(node->get_parameter("k_gains").as_double_array());
  params_.d = to_vec7(node->get_parameter("d_gains").as_double_array());
  params_.max_torque = to_vec7(node->get_parameter("max_torque").as_double_array());
  params_.deadband = node->get_parameter("deadband").as_double();
  params_.max_torque_rate = node->get_parameter("max_torque_rate").as_double();
  max_error_ = node->get_parameter("max_error").as_double();
  stale_timeout_ = node->get_parameter("stale_timeout").as_double();
  ramp_up_rate_ = 1.0 / std::max(node->get_parameter("ramp_time").as_double(), 0.05);
  max_scale_ = node->get_parameter("max_scale").as_double();

  error_buffer_.writeFromNonRT(ErrorSample{});
  scale_buffer_.writeFromNonRT(1.0);
  const std::string prefix = prefix_;
  error_sub_ = node->create_subscription<sensor_msgs::msg::JointState>(
      "~/error", rclcpp::SensorDataQoS().keep_last(1),
      [this, prefix](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->position.size() != msg->name.size()) return;
        std::unordered_map<std::string, double> by_name;
        for (std::size_t i = 0; i < msg->name.size(); ++i) by_name[msg->name[i]] = msg->position[i];
        ErrorSample sample;
        for (std::size_t i = 0; i < kJoints; ++i) {
          auto it = by_name.find(prefix + std::to_string(i + 1));
          if (it == by_name.end() || !std::isfinite(it->second)) return;
          sample.error[i] = it->second;
        }
        sample.received = std::chrono::steady_clock::now();
        sample.valid = true;
        error_buffer_.writeFromNonRT(sample);
      });
  scale_sub_ = node->create_subscription<std_msgs::msg::Float64>(
      "~/stiffness_scale", rclcpp::QoS(1).reliable().transient_local(),
      [this](const std_msgs::msg::Float64::SharedPtr msg) {
        if (std::isfinite(msg->data)) {
          scale_buffer_.writeFromNonRT(std::clamp(msg->data, 0.0, max_scale_));
        }
      });
  status_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>("~/status", 1);
  status_rt_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
      status_pub_);
  RCLCPP_INFO(node->get_logger(), "haptic: k = [%.0f %.0f %.0f %.0f %.0f %.0f %.0f] N*m/rad x scale",
              params_.k[0], params_.k[1], params_.k[2], params_.k[3], params_.k[4], params_.k[5],
              params_.k[6]);
  return CallbackReturn::SUCCESS;
}

CallbackReturn HapticController::on_activate(const rclcpp_lifecycle::State& /*previous_state*/) {
  gain_ = 0.0;  // ramps up: never a torque step at activation
  tau_.fill(0.0);
  error_buffer_.writeFromNonRT(ErrorSample{});  // only errors received from now on count
  since_status_ = 0.0;
  return CallbackReturn::SUCCESS;
}

CallbackReturn HapticController::on_deactivate(const rclcpp_lifecycle::State& /*previous_state*/) {
  for (auto& command : command_interfaces_) {
    (void)command.set_value(0.0);
  }
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type HapticController::update(const rclcpp::Time& /*time*/,
                                                           const rclcpp::Duration& period) {
  const double dt = period.seconds();
  Vec7 dq{};
  for (std::size_t i = 0; i < kJoints; ++i) {
    dq[i] = state_interfaces_[i].get_optional().value_or(0.0);
  }
  const ErrorSample sample = *error_buffer_.readFromRT();
  const double scale = *scale_buffer_.readFromRT();
  const double age =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - sample.received).count();
  const bool fresh = sample.valid && age < stale_timeout_;
  const double max_e = fresh ? max_abs(sample.error) : 0.0;
  const bool guard = fresh && max_e > max_error_;  // sim and robot disagree too much: no spring
  const double target = (fresh && !guard) ? scale : 0.0;
  gain_ = ramp(gain_, target, target > gain_ ? ramp_up_rate_ * std::max(scale, 1.0) : ramp_down_rate_, dt);

  tau_ = haptic_torque(params_, fresh ? sample.error : Vec7{}, dq, gain_, tau_, dt);
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (!command_interfaces_[i].set_value(tau_[i])) {
      RCLCPP_FATAL(get_node()->get_logger(), "failed to set the effort command");
      return controller_interface::return_type::ERROR;
    }
  }

  since_status_ += dt;
  if (since_status_ >= 0.05 && status_rt_) {
    since_status_ = 0.0;
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {gain_, scale, fresh ? 1.0 : 0.0, max_e, max_abs(tau_), guard ? 1.0 : 0.0};
    status_rt_->try_publish(msg);
  }
  return controller_interface::return_type::OK;
}

}  // namespace fr3_haptic_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(fr3_haptic_controller::HapticController,
                       controller_interface::ControllerInterface)
