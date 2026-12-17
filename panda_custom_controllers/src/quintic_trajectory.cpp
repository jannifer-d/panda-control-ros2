#include "panda_custom_controllers/quintic_trajectory.hpp"

#include <cmath>

namespace panda_custom_controllers
{

bool QuinticTrajectory::configure(
  const JointArray & initial_position,
  const JointArray & target_position,
  double duration) noexcept
{
  configured_ = false;
  duration_ = 0.0;

  if (!std::isfinite(duration) || duration <= 0.0) {
    return false;
  }

  for (std::size_t i = 0; i < kNumJoints; ++i) {

    if (!std::isfinite(initial_position[i]) ||
        !std::isfinite(target_position[i]))
    {
      return false;
    }

    if (!std::isfinite(
        target_position[i] - initial_position[i]))
    {
      return false;
    }
  }

  initial_position_ = initial_position;
  target_position_ = target_position;
  duration_ = duration;

  for (std::size_t i = 0; i < kNumJoints; ++i) {
    displacement_[i] =
      target_position_[i] - initial_position_[i];
  }

  configured_ = true;

  return true;
}


QuinticTrajectory::Sample
QuinticTrajectory::evaluate(
  double elapsed_time) const noexcept
{
  Sample sample{};

  if (!configured_ ||
      !std::isfinite(elapsed_time))
  {
    return sample;
  }

  if (elapsed_time <= 0.0) {

    sample.position = initial_position_;

    return sample;
  }

  if (elapsed_time >= duration_) {

    sample.position = target_position_;

    return sample;
  }

  const double s = elapsed_time / duration_;

  const double s2 = s * s;
  const double s3 = s2 * s;
  const double s4 = s3 * s;
  const double s5 = s4 * s;

  const double position_scale =
    10.0 * s3 - 15.0 * s4 + 6.0 * s5;

  const double velocity_scale =
    (30.0 * s2 - 60.0 * s3 + 30.0 * s4)
    / duration_;

  const double acceleration_scale =
    (60.0 * s - 180.0 * s2 + 120.0 * s3)
    / (duration_ * duration_);

  for (std::size_t i = 0; i < kNumJoints; ++i) {

    sample.position[i] =
      initial_position_[i] +
      displacement_[i] * position_scale;

    sample.velocity[i] =
      displacement_[i] * velocity_scale;

    sample.acceleration[i] =
      displacement_[i] * acceleration_scale;
  }

  return sample;
}


bool QuinticTrajectory::is_configured() const noexcept
{
  return configured_;
}


double QuinticTrajectory::duration() const noexcept
{
  return duration_;
}

}  // namespace panda_custom_controllers
