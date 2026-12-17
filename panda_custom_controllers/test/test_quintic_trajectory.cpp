#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "panda_custom_controllers/quintic_trajectory.hpp"

using panda_custom_controllers::QuinticTrajectory;

namespace
{

constexpr double kTolerance = 1e-10;

class QuinticTrajectoryTest : public ::testing::Test
{
protected:

  QuinticTrajectory trajectory;

  QuinticTrajectory::JointArray q0{
    0.0, -0.5, 0.2, -2.0, 0.1, 1.5, 0.7
  };

  QuinticTrajectory::JointArray qf{
    1.0, -1.0, 0.8, -1.5, -0.2, 2.0, 0.7
  };

  double duration = 3.0;

  void SetUp() override
  {
    ASSERT_TRUE(
      trajectory.configure(q0, qf, duration)
    );
  }
};


TEST(QuinticTrajectoryStandalone, DefaultConfiguration)
{
  QuinticTrajectory generator;

  EXPECT_FALSE(generator.is_configured());
  EXPECT_DOUBLE_EQ(generator.duration(), 0.0);
}


TEST_F(QuinticTrajectoryTest, ValidConfiguration)
{
  EXPECT_TRUE(trajectory.is_configured());
  EXPECT_DOUBLE_EQ(trajectory.duration(), duration);
}


TEST_F(QuinticTrajectoryTest, InvalidDuration)
{
  EXPECT_FALSE(trajectory.configure(q0, qf, 0.0));

  EXPECT_FALSE(trajectory.configure(q0, qf, -1.0));

  EXPECT_FALSE(
    trajectory.configure(
      q0, qf,
      std::numeric_limits<double>::infinity()
    )
  );

  EXPECT_FALSE(
    trajectory.configure(
      q0, qf,
      std::numeric_limits<double>::quiet_NaN()
    )
  );

  EXPECT_FALSE(trajectory.is_configured());
}


TEST_F(QuinticTrajectoryTest, InvalidJointPositions)
{
  auto invalid_q0 = q0;

  invalid_q0[2] =
    std::numeric_limits<double>::quiet_NaN();

  EXPECT_FALSE(
    trajectory.configure(invalid_q0, qf, duration)
  );

  auto invalid_qf = qf;

  invalid_qf[4] =
    std::numeric_limits<double>::infinity();

  EXPECT_FALSE(
    trajectory.configure(q0, invalid_qf, duration)
  );
}


TEST_F(QuinticTrajectoryTest, StartBoundary)
{
  const auto sample = trajectory.evaluate(0.0);

  for (std::size_t i = 0; i < 7; ++i) {

    EXPECT_NEAR(
      sample.position[i], q0[i], kTolerance
    );

    EXPECT_NEAR(
      sample.velocity[i], 0.0, kTolerance
    );

    EXPECT_NEAR(
      sample.acceleration[i], 0.0, kTolerance
    );
  }
}


TEST_F(QuinticTrajectoryTest, EndBoundary)
{
  const auto sample =
    trajectory.evaluate(duration);

  for (std::size_t i = 0; i < 7; ++i) {

    EXPECT_NEAR(
      sample.position[i], qf[i], kTolerance
    );

    EXPECT_NEAR(
      sample.velocity[i], 0.0, kTolerance
    );

    EXPECT_NEAR(
      sample.acceleration[i], 0.0, kTolerance
    );
  }
}


TEST_F(QuinticTrajectoryTest, Midpoint)
{
  const auto sample =
    trajectory.evaluate(duration / 2.0);

  for (std::size_t i = 0; i < 7; ++i) {

    const double displacement = qf[i] - q0[i];

    EXPECT_NEAR(
      sample.position[i],
      q0[i] + 0.5 * displacement,
      kTolerance
    );

    EXPECT_NEAR(
      sample.velocity[i],
      1.875 * displacement / duration,
      kTolerance
    );

    EXPECT_NEAR(
      sample.acceleration[i],
      0.0,
      kTolerance
    );
  }
}


TEST_F(QuinticTrajectoryTest, TimeClamping)
{
  const auto before = trajectory.evaluate(-1.0);

  const auto after =
    trajectory.evaluate(duration + 1.0);

  for (std::size_t i = 0; i < 7; ++i) {

    EXPECT_DOUBLE_EQ(before.position[i], q0[i]);
    EXPECT_DOUBLE_EQ(after.position[i], qf[i]);

    EXPECT_DOUBLE_EQ(before.velocity[i], 0.0);
    EXPECT_DOUBLE_EQ(after.velocity[i], 0.0);

    EXPECT_DOUBLE_EQ(before.acceleration[i], 0.0);
    EXPECT_DOUBLE_EQ(after.acceleration[i], 0.0);
  }
}


TEST_F(QuinticTrajectoryTest, EndpointContinuity)
{
  const double epsilon = 1e-6;

  const auto start =
    trajectory.evaluate(epsilon);

  const auto end =
    trajectory.evaluate(duration - epsilon);

  for (std::size_t i = 0; i < 7; ++i) {

    EXPECT_NEAR(start.position[i], q0[i], 1e-8);
    EXPECT_NEAR(end.position[i], qf[i], 1e-8);

    EXPECT_NEAR(start.velocity[i], 0.0, 1e-8);
    EXPECT_NEAR(end.velocity[i], 0.0, 1e-8);

    EXPECT_NEAR(start.acceleration[i], 0.0, 1e-5);
    EXPECT_NEAR(end.acceleration[i], 0.0, 1e-5);
  }
}


TEST_F(QuinticTrajectoryTest, AnalyticalDerivatives)
{
  const double h = 1e-5;

  for (int k = 1; k < 10; ++k) {

    const double t = duration * k / 10.0;

    const auto previous =
      trajectory.evaluate(t - h);

    const auto current =
      trajectory.evaluate(t);

    const auto next =
      trajectory.evaluate(t + h);

    for (std::size_t i = 0; i < 7; ++i) {

      const double numerical_velocity =
        (next.position[i] - previous.position[i])
        / (2.0 * h);

      const double numerical_acceleration =
        (next.velocity[i] - previous.velocity[i])
        / (2.0 * h);

      EXPECT_NEAR(
        current.velocity[i],
        numerical_velocity,
        1e-7
      );

      EXPECT_NEAR(
        current.acceleration[i],
        numerical_acceleration,
        1e-7
      );
    }
  }
}


TEST_F(QuinticTrajectoryTest, StationaryJoint)
{
  for (int k = 0; k <= 10; ++k) {

    const auto sample =
      trajectory.evaluate(duration * k / 10.0);

    EXPECT_NEAR(sample.position[6], q0[6], kTolerance);
    EXPECT_NEAR(sample.velocity[6], 0.0, kTolerance);
    EXPECT_NEAR(sample.acceleration[6], 0.0, kTolerance);
  }
}


TEST_F(QuinticTrajectoryTest, Reconfiguration)
{
  ASSERT_TRUE(
    trajectory.configure(qf, q0, 5.0)
  );

  EXPECT_DOUBLE_EQ(trajectory.duration(), 5.0);

  const auto start = trajectory.evaluate(0.0);
  const auto end = trajectory.evaluate(5.0);

  for (std::size_t i = 0; i < 7; ++i) {

    EXPECT_DOUBLE_EQ(start.position[i], qf[i]);
    EXPECT_DOUBLE_EQ(end.position[i], q0[i]);
  }
}

}  // namespace
