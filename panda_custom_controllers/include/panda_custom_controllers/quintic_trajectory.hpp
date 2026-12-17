#ifndef PANDA_CUSTOM_CONTROLLERS__QUINTIC_TRAJECTORY_HPP_
#define PANDA_CUSTOM_CONTROLLERS__QUINTIC_TRAJECTORY_HPP_

#include <array>
#include <cstddef>

namespace panda_custom_controllers
{

class QuinticTrajectory
{
public:

  static constexpr std::size_t kNumJoints = 7;

  using JointArray = std::array<double, kNumJoints>;

  struct Sample
  {
    JointArray position{};
    JointArray velocity{};
    JointArray acceleration{};
  };

  QuinticTrajectory() = default;

  bool configure(
    const JointArray & initial_position,
    const JointArray & target_position,
    double duration) noexcept;

  Sample evaluate(double elapsed_time) const noexcept;

  bool is_configured() const noexcept;

  double duration() const noexcept;

private:

  JointArray initial_position_{};
  JointArray target_position_{};
  JointArray displacement_{};

  double duration_{0.0};

  bool configured_{false};
};

}  // namespace panda_custom_controllers

#endif
