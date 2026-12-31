#include "grasp_hexapod_bt_control/safety.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace bt {
Feedback feedback(int leg, int second = 10) {
  Feedback sample;
  sample.header.stamp.sec = second;
  const auto q = core::makeQStand();
  for (int i : {2, 0, 1}) {
    sample.name.push_back(std::string(core::kLegNames[leg]) + "_" + core::kJointNames[i] + "_joint");
    sample.position.push_back(q[leg][i]);
  }
  return sample;
}

TEST(Feedback, CompleteFrameWithNamedAnglesAndTwoClocks) {
  Frame frame;
  for (int i = 0; i < 6; ++i) {
    EXPECT_FALSE(frame.take());
    ASSERT_TRUE(frame.accept(i, feedback(i), 10000000000LL, 1.));
    EXPECT_TRUE(frame.q[i].isApprox(core::makeQStand()[i]));
  }
  EXPECT_TRUE(frame.healthy(10050000000LL, 1.05));
  EXPECT_FALSE(frame.healthy(10400000000LL, 1.05));
  EXPECT_FALSE(frame.healthy(10050000000LL, 1.4));
  EXPECT_TRUE(frame.take());
  EXPECT_FALSE(frame.take());
  EXPECT_FALSE(frame.accept(0, feedback(0), 10000000000LL, 1.));
  EXPECT_FALSE(frame.accept(0, feedback(0, 9), 10000000000LL, 1.));
  auto sample = feedback(0);
  sample.header.stamp.nanosec = 230000000;
  EXPECT_TRUE(frame.accept(0, sample, 10230000000LL, 1.23));
  EXPECT_FALSE(frame.healthy(10230000000LL, 1.23));
  EXPECT_FALSE(frame.take());
}

TEST(Feedback, RejectMalformedAndStale) {
  Frame frame;
  auto bad = [&](const auto& sample) { return !frame.accept(0, sample, 10000000000LL, 1.); };
  EXPECT_TRUE(bad(feedback(0, 9)));
  EXPECT_TRUE(bad(feedback(0, 11)));
  EXPECT_TRUE(bad(feedback(1)));
  auto sample = feedback(0);
  sample.position[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(bad(sample));
  sample.position[0] = 2.5;
  EXPECT_TRUE(bad(sample));
  sample.position[0] = 0.;
  sample.name[0] = sample.name[1];
  EXPECT_TRUE(bad(sample));
  sample.position.pop_back();
  EXPECT_TRUE(bad(sample));
  EXPECT_EQ(frame.stamp[0], 0);
}

TEST(ControlCadence, WaitForEveryLegBeforeAndAfterGrid) {
  constexpr double dt = 1. / 30.;
  ControlCadence cadence(dt);
  Frame frame;
  for (int i = 0; i < 6; ++i) ASSERT_TRUE(frame.accept(i, feedback(i), 10000000000LL, 0.));
  ASSERT_TRUE(cadence.take(0., frame));
  for (int i = 0; i < 5; ++i) {
    auto msg = feedback(i);
    msg.header.stamp.nanosec = 32000000;
    ASSERT_TRUE(frame.accept(i, msg, 10032000000LL, .032));
  }
  EXPECT_FALSE(cadence.take(dt, frame));
  EXPECT_FALSE(frame.accept(5, feedback(5), 10034000000LL, .034));
  EXPECT_FALSE(frame.accept(5, feedback(5, 11), 10034000000LL, .034));
  EXPECT_FALSE(cadence.take(.034, frame));
  auto last = feedback(5);
  last.header.stamp.nanosec = 34000000;
  ASSERT_TRUE(frame.accept(5, last, 10034000000LL, .034));
  ASSERT_TRUE(cadence.take(.034, frame));
  EXPECT_FALSE(cadence.take(.034, frame));
  frame.fresh.set();
  EXPECT_FALSE(cadence.take(2 * dt - .000001, frame));
  EXPECT_TRUE(frame.fresh.all());
  EXPECT_TRUE(cadence.take(2 * dt, frame));  // Sub-millisecond lateness preserved the grid.
  EXPECT_FALSE(cadence.take(3 * dt, frame));
}

TEST(ControlCadence, LateFramesAndLongPausesCannotCatchUp) {
  constexpr double dt = 1. / 30.;
  ControlCadence cadence(dt);
  Frame frame;
  auto full = [&](double now) {
    frame.fresh.set();
    return cadence.take(now, frame);
  };
  ASSERT_TRUE(full(0.));
  ASSERT_TRUE(full(dt + .002));
  EXPECT_FALSE(full(2 * dt));
  EXPECT_TRUE(full(dt + .002 + dt));
  ASSERT_TRUE(full(8.));
  EXPECT_FALSE(full(8.));
  EXPECT_FALSE(full(8. + dt - .0001));
  EXPECT_TRUE(full(8. + dt));
}

TEST(ControlCadence, ContinuousKilohertzFeedbackDoesNotAccelerate) {
  constexpr double dt = 1. / 30.;
  ControlCadence cadence(dt);
  Frame frame;
  int count = 0;
  double last = -1.;
  for (int i = 0; i < 10000; ++i) {
    double now = i * .001;
    frame.fresh.set();
    if (!cadence.take(now, frame)) continue;
    EXPECT_GE(now - last, dt - .001);
    EXPECT_GE(now + 1e-10, count * dt);
    ++count;
    last = now;
  }
  EXPECT_EQ(count, 300);
}

TEST(ControlCadence, OppositeBoardPhasesDoNotLoseAPeriod) {
  constexpr double dt = 1. / 30.;
  ControlCadence cadence(dt);
  Frame frame;
  for (int cycle = 0; cycle < 600; ++cycle) {
    const double grid = cycle * dt;
    for (int leg = 0; leg < 3; ++leg) frame.fresh.set(leg);
    EXPECT_FALSE(cadence.take(grid, frame));
    for (int leg = 3; leg < 6; ++leg) frame.fresh.set(leg);
    const double arrival = grid + (cycle % 2 ? .0008 : .0002);
    bool moved = cadence.take(arrival, frame);
    if (!moved) moved = cadence.take(grid + .00095, frame);
    ASSERT_TRUE(moved) << cycle;
  }
}

TEST(Command, LegacyRightForwardYaw) {
  Twist input;
  input.linear.x = .4;
  input.linear.y = -.3;
  input.angular.z = 1.;
  auto result = command(input, .2, .955);
  EXPECT_NEAR(result[0], -.12, 1e-10);
  EXPECT_NEAR(result[1], .16, 1e-10);
  EXPECT_DOUBLE_EQ(result[2], 0.);
  EXPECT_DOUBLE_EQ(result[3], .955);
  input.linear.x = std::numeric_limits<double>::infinity();
  EXPECT_TRUE(command(input, .2, .955).isZero());
}
}  // namespace bt
