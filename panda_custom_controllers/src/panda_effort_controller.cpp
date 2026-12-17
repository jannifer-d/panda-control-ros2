
#include "panda_custom_controllers/panda_effort_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace panda_custom_controllers
{

void PandaEffortController::reset_timing_statistics()
{
  update_count_ = 0;
  valid_period_count_ = 0;
  zero_period_count_ = 0;
  negative_period_count_ = 0;

  min_period_s_ =
    std::numeric_limits<double>::infinity();

  max_period_s_ = 0.0;
  mean_period_s_ = 0.0;
  period_m2_ = 0.0;
  max_abs_jitter_s_ = 0.0;
}

void PandaEffortController::record_timing(double dt)
{
  ++update_count_;

  if (dt == 0.0) {
    ++zero_period_count_;
    return;
  }

  if (dt < 0.0) {
    ++negative_period_count_;
    return;
  }

  ++valid_period_count_;

  min_period_s_ = std::min(min_period_s_, dt);
  max_period_s_ = std::max(max_period_s_, dt);

  // Welford's online mean and variance
  const double delta = dt - mean_period_s_;

  mean_period_s_ +=
    delta / static_cast<double>(valid_period_count_);

  const double delta2 = dt - mean_period_s_;

  period_m2_ += delta * delta2;

  max_abs_jitter_s_ = std::max(
    max_abs_jitter_s_,
    std::abs(dt - nominal_period_s_));
}

void PandaEffortController::report_timing_statistics()
{
  const auto logger = get_node()->get_logger();

  RCLCPP_INFO(logger, "===== CONTROLLER TIMING =====");

  RCLCPP_INFO(
    logger, "Total updates: %llu",
    static_cast<unsigned long long>(update_count_));

  RCLCPP_INFO(
    logger, "Valid positive periods: %llu",
    static_cast<unsigned long long>(valid_period_count_));

  RCLCPP_INFO(
    logger, "Zero periods: %llu",
    static_cast<unsigned long long>(zero_period_count_));

  RCLCPP_INFO(
    logger, "Negative periods: %llu",
    static_cast<unsigned long long>(negative_period_count_));

  if (valid_period_count_ == 0) {
    RCLCPP_WARN(logger, "No positive periods recorded");
    return;
  }

  const double variance = std::max(
    0.0,
    period_m2_ /
    static_cast<double>(valid_period_count_));

  const double stddev = std::sqrt(variance);

  RCLCPP_INFO(
    logger, "Nominal period: %.6f ms",
    nominal_period_s_ * 1000.0);

  RCLCPP_INFO(
    logger, "Minimum period: %.6f ms",
    min_period_s_ * 1000.0);

  RCLCPP_INFO(
    logger, "Maximum period: %.6f ms",
    max_period_s_ * 1000.0);

  RCLCPP_INFO(
    logger, "Mean positive period: %.6f ms",
    mean_period_s_ * 1000.0);

  RCLCPP_INFO(
    logger, "Period standard deviation: %.6f ms",
    stddev * 1000.0);

  RCLCPP_INFO(
    logger, "Positive-period frequency: %.3f Hz",
    1.0 / mean_period_s_);

  RCLCPP_INFO(
    logger, "Maximum absolute positive-period jitter: %.6f ms",
    max_abs_jitter_s_ * 1000.0);

  RCLCPP_INFO(
    logger, "Accumulated positive period: %.6f s",
    mean_period_s_ *
    static_cast<double>(valid_period_count_));

  RCLCPP_INFO(logger, "=============================");
}

controller_interface::CallbackReturn
PandaEffortController::on_init()
{
  joint_names_ = {
    "panda_joint1",
    "panda_joint2",
    "panda_joint3",
    "panda_joint4",
    "panda_joint5",
    "panda_joint6",
    "panda_joint7"
  };

  desired_positions_.fill(0.0);

  auto_declare<bool>("zero_torque_mode", true);

  auto_declare<bool>("debug_enabled", true);

  auto_declare<std::int64_t>(
    "debug_publish_every_n_updates", 10);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
PandaEffortController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;

  config.type =
    controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto & joint : joint_names_) {
    config.names.push_back(
      joint + "/" + hardware_interface::HW_IF_EFFORT);
  }

  return config;
}

controller_interface::InterfaceConfiguration
PandaEffortController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;

  config.type =
    controller_interface::interface_configuration_type::INDIVIDUAL;

  for (const auto & joint : joint_names_) {
    config.names.push_back(
      joint + "/" + hardware_interface::HW_IF_POSITION);

    config.names.push_back(
      joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }

  return config;
}

controller_interface::CallbackReturn
PandaEffortController::on_configure(
  const rclcpp_lifecycle::State &)
{
  zero_torque_mode_ =
    get_node()->get_parameter("zero_torque_mode").as_bool();

  debug_enabled_ =
    get_node()->get_parameter("debug_enabled").as_bool();

  debug_publish_every_n_updates_ =
    get_node()->get_parameter(
      "debug_publish_every_n_updates").as_int();

  if (debug_publish_every_n_updates_ < 1) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Debug publishing interval must be at least one update");

    return controller_interface::CallbackReturn::ERROR;
  }

  debug_publisher_.reset();

  if (debug_enabled_) {
    debug_publisher_ = std::make_unique<
      realtime_tools::RealtimePublisher<DebugMessage>>(
        get_node(),
        "~/debug",
        rclcpp::QoS(10).best_effort());

    RCLCPP_INFO(
      get_node()->get_logger(),
      "Real-time debug publisher initialized");
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Panda effort controller configured. Zero torque mode: %s",
    zero_torque_mode_ ? "enabled" : "disabled");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
PandaEffortController::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (state_interfaces_.size() != 14 ||
      command_interfaces_.size() != 7)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Expected 14 state interfaces and 7 command interfaces");

    return controller_interface::CallbackReturn::ERROR;
  }

  // Verify joint state and command interface ordering.
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {

    const auto expected_position =
      joint_names_[i] + "/position";

    const auto expected_velocity =
      joint_names_[i] + "/velocity";

    const auto expected_effort =
      joint_names_[i] + "/effort";

    if (
      state_interfaces_[2 * i].get_name() != expected_position ||
      state_interfaces_[2 * i + 1].get_name() != expected_velocity ||
      command_interfaces_[i].get_name() != expected_effort)
    {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Interface ordering mismatch for joint %s",
        joint_names_[i].c_str());

      return controller_interface::CallbackReturn::ERROR;
    }
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "All seven joint interface mappings verified");

  reset_timing_statistics();

  debug_publish_count_ = 0;
  debug_drop_count_ = 0;

  // Capture the current joint positions as initial targets.
  for (std::size_t i = 0; i < 7; ++i) {
    const auto position =
      state_interfaces_[2 * i].get_optional<double>();

    if (!position.has_value() ||
        !std::isfinite(*position)) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Invalid initial joint position");

      return controller_interface::CallbackReturn::ERROR;
    }

    desired_positions_[i] = *position;
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Panda effort controller activated with initial joint positions");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
PandaEffortController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  bool commands_cleared = true;

  for (auto & interface : command_interfaces_) {
    if (!interface.set_value(0.0)) {
      commands_cleared = false;
    }
  }

  report_timing_statistics();

  RCLCPP_INFO(
    get_node()->get_logger(),
    "===== DEBUG TELEMETRY =====");

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Accepted publish requests: %llu",
    static_cast<unsigned long long>(
      debug_publish_count_));

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Skipped publish requests: %llu",
    static_cast<unsigned long long>(
      debug_drop_count_));

  RCLCPP_INFO(
    get_node()->get_logger(),
    "===========================");

  if (!commands_cleared) {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Failed to clear one or more torque commands");

    return controller_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Panda effort controller deactivated");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type
PandaEffortController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  const double dt = period.seconds();

  record_timing(dt);

  if (state_interfaces_.size() != 14 ||
      command_interfaces_.size() != 7)
  {
    return controller_interface::return_type::ERROR;
  }

  const bool publish_debug =
    debug_enabled_ &&
    debug_publisher_ &&
    (update_count_ %
      static_cast<std::uint64_t>(
        debug_publish_every_n_updates_) == 0);

  for (std::size_t i = 0; i < 7; ++i) {

    const auto position =
      state_interfaces_[2 * i].get_optional<double>();

    const auto velocity =
      state_interfaces_[2 * i + 1].get_optional<double>();

    if (!position.has_value() ||
        !velocity.has_value() ||
        !std::isfinite(*position) ||
        !std::isfinite(*velocity))
    {
      return controller_interface::return_type::ERROR;
    }

    const double error =
      desired_positions_[i] - *position;

    double effort = 0.0;

    if (!zero_torque_mode_) {
      effort = kp_ * error - kd_ * (*velocity);
      effort = std::clamp(effort, -5.0, 5.0);
    }

    if (!command_interfaces_[i].set_value(effort)) {
      return controller_interface::return_type::ERROR;
    }

    if (publish_debug) {
      debug_message_.q[i] = *position;
      debug_message_.dq[i] = *velocity;

      debug_message_.q_ref[i] =
        desired_positions_[i];

      debug_message_.dq_ref[i] = 0.0;

      debug_message_.position_error[i] = error;

      debug_message_.tau_cmd[i] = effort;
    }
  }

  if (publish_debug) {

    debug_message_.stamp = time;
    debug_message_.update_index = update_count_;
    debug_message_.dt = dt;

    debug_message_.zero_torque_mode =
      zero_torque_mode_;

    if (debug_publisher_->try_publish(debug_message_)) {
      ++debug_publish_count_;
    } else {
      ++debug_drop_count_;
    }
  }

  return controller_interface::return_type::OK;
}

}  // namespace panda_custom_controllers

PLUGINLIB_EXPORT_CLASS(
  panda_custom_controllers::PandaEffortController,
  controller_interface::ControllerInterface)

