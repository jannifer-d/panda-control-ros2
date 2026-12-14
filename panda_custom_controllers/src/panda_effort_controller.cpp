
#include "panda_custom_controllers/panda_effort_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace panda_custom_controllers
{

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

  // Capture the current joint positions as initial targets.
  for (std::size_t i = 0; i < 7; ++i) {
    const double position =
      state_interfaces_[2 * i].get_value();

    if (!std::isfinite(position)) {
      RCLCPP_ERROR(
        get_node()->get_logger(),
        "Invalid initial joint position");

      return controller_interface::CallbackReturn::ERROR;
    }

    desired_positions_[i] = position;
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
  for (auto & interface : command_interfaces_) {
    interface.set_value(0.0);
  }

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Panda effort controller deactivated");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type
PandaEffortController::update(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (state_interfaces_.size() != 14 ||
      command_interfaces_.size() != 7)
  {
    return controller_interface::return_type::ERROR;
  }

  for (std::size_t i = 0; i < 7; ++i) {

    const double position =
      state_interfaces_[2 * i].get_value();

    const double velocity =
      state_interfaces_[2 * i + 1].get_value();

    if (!std::isfinite(position) || !std::isfinite(velocity)) {
      return controller_interface::return_type::ERROR;
    }

    const double error =
      desired_positions_[i] - position;

    double effort = 0.0;

    if (!zero_torque_mode_) {
      effort = kp_ * error - kd_ * velocity;
      effort = std::clamp(effort, -5.0, 5.0);
    }

    if (!command_interfaces_[i].set_value(effort)) {
      return controller_interface::return_type::ERROR;
    }
  }

  return controller_interface::return_type::OK;
}

}  // namespace panda_custom_controllers

PLUGINLIB_EXPORT_CLASS(
  panda_custom_controllers::PandaEffortController,
  controller_interface::ControllerInterface)

