#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "arm_hardware/command_limiter.hpp"

using arm_hardware::CommandLimiter;

namespace
{
constexpr double kDt = 0.02;       // 50 Hz
constexpr double kVmax = 3.0;
constexpr double kAmax = 3.0;

struct Peaks
{
  double velocity{0.0};
  double acceleration{0.0};
  double max_position{-1e9};
  double min_position{1e9};
};

/// target(t) 를 따라가게 하면서 실제 출력의 최대 속도/가속도를 잰다.
template<typename TargetFn>
Peaks run(CommandLimiter & limiter, TargetFn target, double duration, double * final = nullptr)
{
  Peaks peaks;
  double prev = limiter.position();
  double prev_velocity = 0.0;
  for (double t = kDt; t <= duration; t += kDt) {
    const double out = limiter.update(target(t), kDt);
    const double velocity = (out - prev) / kDt;
    peaks.velocity = std::max(peaks.velocity, std::abs(velocity));
    peaks.acceleration = std::max(peaks.acceleration, std::abs(velocity - prev_velocity) / kDt);
    peaks.max_position = std::max(peaks.max_position, out);
    peaks.min_position = std::min(peaks.min_position, out);
    prev = out;
    prev_velocity = velocity;
  }
  if (final != nullptr) {
    *final = prev;
  }
  return peaks;
}
}  // namespace

TEST(CommandLimiter, StepCommandIsSpreadOutWithinLimits)
{
  CommandLimiter limiter(-1.5, 1.5, kVmax, kAmax);
  limiter.reset(0.0);
  double final = 0.0;
  const Peaks peaks = run(limiter, [](double) {return 1.0;}, 4.0, &final);

  EXPECT_LE(peaks.velocity, kVmax + 1e-9);
  EXPECT_LE(peaks.acceleration, kAmax + 1e-6);
  EXPECT_NEAR(final, 1.0, 1e-3);                 // 결국 도착
  EXPECT_LE(peaks.max_position, 1.0 + 2e-3);     // 넘치지 않음
}

TEST(CommandLimiter, VelocityLimitHoldsOnLongMove)
{
  CommandLimiter limiter(-10.0, 10.0, 0.5, 50.0);
  limiter.reset(0.0);
  const Peaks peaks = run(limiter, [](double) {return 5.0;}, 3.0);
  EXPECT_LE(peaks.velocity, 0.5 + 1e-9);
  EXPECT_GT(peaks.velocity, 0.49);               // 상한까지는 쓴다
}

TEST(CommandLimiter, SmoothTrajectoryWithinLimitsPassesThrough)
{
  // 3차 보간, 최대 가속도가 상한의 80% 가 되는 시간
  const double d = 1.2;
  const double T = std::sqrt(6.0 * d / (0.8 * kAmax));
  auto cubic = [&](double t) {
      const double s = std::min(t / T, 1.0);
      return d * (3.0 * s * s - 2.0 * s * s * s);
    };
  CommandLimiter limiter(-1.5, 1.5, kVmax, kAmax);
  limiter.reset(0.0);
  double worst = 0.0;
  for (double t = kDt; t <= T + 0.5; t += kDt) {
    worst = std::max(worst, std::abs(limiter.update(cubic(t), kDt) - cubic(t)));
  }
  EXPECT_LT(worst, 0.01);                        // 0.6 도 이내로 그대로 따라감
  EXPECT_NEAR(limiter.position(), d, 1e-4);
}

TEST(CommandLimiter, SoftLimitsClampTarget)
{
  CommandLimiter limiter(-0.5, 0.2, kVmax, kAmax);
  limiter.reset(0.0);
  double final = 0.0;
  Peaks peaks = run(limiter, [](double) {return 3.0;}, 3.0, &final);
  EXPECT_NEAR(final, 0.2, 1e-9);
  EXPECT_LE(peaks.max_position, 0.2 + 1e-12);

  peaks = run(limiter, [](double) {return -3.0;}, 3.0, &final);
  EXPECT_NEAR(final, -0.5, 1e-9);
  EXPECT_GE(peaks.min_position, -0.5 - 1e-12);
}

TEST(CommandLimiter, NanCommandHoldsPosition)
{
  CommandLimiter limiter(-1.5, 1.5, kVmax, kAmax);
  limiter.reset(0.3);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (int i = 0; i < 50; ++i) {
    EXPECT_DOUBLE_EQ(limiter.update(nan, kDt), 0.3);
  }
}

TEST(CommandLimiter, TargetReversalStaysWithinLimits)
{
  CommandLimiter limiter(-1.5, 1.5, kVmax, kAmax);
  limiter.reset(0.0);
  const Peaks peaks = run(
    limiter, [](double t) {return std::fmod(t, 1.0) < 0.5 ? 1.0 : -1.0;}, 6.0);
  EXPECT_LE(peaks.velocity, kVmax + 1e-9);
  EXPECT_LE(peaks.acceleration, kAmax + 1e-6);
}

TEST(CommandLimiter, ResetOutsideLimitsStartsAtNearestLimit)
{
  CommandLimiter limiter(-0.5, 0.2, kVmax, kAmax);
  limiter.reset(1.0);
  EXPECT_DOUBLE_EQ(limiter.position(), 0.2);
}
