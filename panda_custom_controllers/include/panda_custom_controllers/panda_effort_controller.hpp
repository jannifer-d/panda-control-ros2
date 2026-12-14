
#ifndef PANDA_CUSTOM_CONTROLLERS__PANDA_EFFORT_CONTROLLER_HPP_
#define PANDA_CUSTOM_CONTROLLERS__PANDA_EFFORT_CONTROLLER_HPP_

#include <array>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace panda_custom_controllers
{

class PandaEffortController
  : public controller_interface::ControllerInterface
{
public:

  PandaEffortController() = default;

  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:

  std::vector<std::string> joint_names_;

  std::array<double, 7> desired_positions_{};

  bool zero_torque_mode_{true};

  double kp_{20.0};
  double kd_{2.0};
};

}  // namespace panda_custom_controllers

#endif  // PANDA_CUSTOM_CONTROLLERS__PANDA_EFFORT_CONTROLLER_HPP_
