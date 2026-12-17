
#ifndef PANDA_CUSTOM_CONTROLLERS__PANDA_EFFORT_CONTROLLER_HPP_
#define PANDA_CUSTOM_CONTROLLERS__PANDA_EFFORT_CONTROLLER_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "panda_custom_controllers/msg/controller_debug.hpp"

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

  // Controller timing statistics
  std::uint64_t update_count_{0};
  std::uint64_t valid_period_count_{0};
  std::uint64_t zero_period_count_{0};
  std::uint64_t negative_period_count_{0};

  double nominal_period_s_{0.001};

  double min_period_s_{
    std::numeric_limits<double>::infinity()};

  double max_period_s_{0.0};
  double mean_period_s_{0.0};
  double period_m2_{0.0};
  double max_abs_jitter_s_{0.0};

  void reset_timing_statistics();
  void record_timing(double dt);
  void report_timing_statistics();

  // Real-time controller telemetry
  using DebugMessage =
    panda_custom_controllers::msg::ControllerDebug;

  std::unique_ptr<
    realtime_tools::RealtimePublisher<DebugMessage>>
    debug_publisher_;

  DebugMessage debug_message_{};

  bool debug_enabled_{true};

  std::int64_t debug_publish_every_n_updates_{10};

  std::uint64_t debug_publish_count_{0};
  std::uint64_t debug_drop_count_{0};

  bool zero_torque_mode_{true};

  double kp_{20.0};
  double kd_{2.0};
};

}  // namespace panda_custom_controllers

#endif  // PANDA_CUSTOM_CONTROLLERS__PANDA_EFFORT_CONTROLLER_HPP_
