#include "board.hpp"
#include "serial.hpp"

#include <gtest/gtest.h>
#include <limits>
#include <poll.h>
#include <pty.h>
#include <thread>
#include <unistd.h>

using namespace std::chrono_literals;
namespace servo {

TEST(Board, WritesRequireDedicatedNamespace) {
  for (const auto* ns : {"", "/", "/hexapod_sim", "/hexapod_sim/left",
                         "/grasp_hexapod_preview", "/lab/grasp_hexapod_preview"}) {
    EXPECT_FALSE(permitsSerialWrites(ns));
  }
  EXPECT_TRUE(permitsSerialWrites("/test_pty_boards"));
}

TEST(Board, IdOrderDirectionsStandAndUnits) {
  const auto left = Board::forSide("left"), right = Board::forSide("right");
  EXPECT_THROW(Board::forSide("bad"), std::invalid_argument);
  EXPECT_EQ(left.first_id, 1);
  EXPECT_EQ(right.first_id, 10);
  EXPECT_EQ(left.legs, (std::array<std::string, 3>{"lf", "lm", "lb"}));
  EXPECT_EQ(right.legs, (std::array<std::string, 3>{"rf", "rm", "rb"}));
  EXPECT_EQ(left.directions, (std::array<int, 3>{1, 1, 1}));
  EXPECT_EQ(right.directions, (std::array<int, 3>{1, -1, -1}));
  EXPECT_NEAR(left.stand()[0], -0.1745295, 1e-6);
  EXPECT_NEAR(right.stand()[0], 0.1745363, 1e-6);
  EXPECT_EQ(lx::radToServo(M_PI / 3, right.directions[1]), 250);
  EXPECT_NEAR(lx::servoToRad(250, -1), M_PI / 3, 1e-12);
}

TEST(Board, FreshCompleteBatchOnlyAndPriorityUnload) {
  const auto now = Clock::now();
  Commands cmd(Board::forSide("left"));
  std::vector<double> q(10);
  q[0] = 1;
  cmd.accept(0, q, now);
  cmd.accept(1, q, now);
  EXPECT_EQ(cmd.take(now), Commands::Action::None);
  cmd.accept(2, q, now + 101ms);
  EXPECT_EQ(cmd.take(now + 101ms), Commands::Action::None);
  for (int i = 0; i < 3; ++i) cmd.accept(i, q, now);
  EXPECT_EQ(cmd.take(now), Commands::Action::Move);
  EXPECT_EQ(cmd.take(now), Commands::Action::None);
  cmd.accept(0, std::vector<double>(10), now);
  for (int i = 0; i < 3; ++i) cmd.accept(i, q, now);
  EXPECT_EQ(cmd.take(now), Commands::Action::Unload);
  EXPECT_EQ(cmd.take(now), Commands::Action::None);
}

TEST(Board, InvalidInputCancelsPendingBatch) {
  Commands cmd(Board::forSide("right"));
  const auto now = Clock::now();
  std::vector<double> q(10);
  q[0] = 1;
  for (int i = 0; i < 3; ++i) cmd.accept(i, q, now);
  EXPECT_FALSE(cmd.accept(0, {1, 2, 3}, now));
  EXPECT_EQ(cmd.take(now), Commands::Action::None);
  q[0] = .9;
  EXPECT_FALSE(cmd.accept(0, q, now));
  q[0] = 1;
  q[1] = .70;  // rm thigh limit is .698 rad
  EXPECT_FALSE(cmd.accept(1, q, now));
  q[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(cmd.accept(1, q, now));
}

TEST(Gripper, ReadbackLimitsRestrictionAndReset) {
  Gripper g;
  using V = Gripper::Verdict;
  EXPECT_EQ(g.check(820, 840), V::Reached);
  EXPECT_EQ(g.check(861, 840), V::InTransit);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(g.check(790, 840), V::InTransit);
  EXPECT_EQ(g.check(791, 840), V::InTransit);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(g.check(790, 840), V::InTransit);
  EXPECT_EQ(g.check(790, 840), V::Restricted);
  EXPECT_TRUE(g.restricted);
  EXPECT_EQ(g.check(704, 683), V::InTransit);
  EXPECT_TRUE(g.restricted);
  EXPECT_EQ(g.check(703, 683), V::Reached);
  EXPECT_FALSE(g.restricted);
}

TEST(Protocol, PacketBoundariesAndChecksum) {
  EXPECT_EQ(packet(3, 28), (Bytes{0x55, 0x55, 3, 3, 28, 0xdd}));
  Bytes valid{0x55, 0x55, 2, 5, 28, 0xf4, 1, 0xe7};
  EXPECT_EQ(positionReply(valid, 2), 500);
  EXPECT_FALSE(positionReply(valid, 1));
  EXPECT_FALSE(positionReply(packet(2, 27, {0xf4, 1}), 2));
  EXPECT_FALSE(positionReply(packet(2, 28, {0xe9, 3}), 2));
  for (size_t i = 0; i < valid.size(); ++i) {
    auto bad = valid;
    bad[i] ^= 1;
    EXPECT_FALSE(positionReply(bad, 2));
  }
  valid.pop_back();
  EXPECT_FALSE(positionReply(valid, 2));
}

class Pty : public testing::Test {
 protected:
  int master = -1, slave = -1;
  char path[128]{};
  void SetUp() override { ASSERT_EQ(openpty(&master, &slave, path, nullptr, nullptr), 0); }
  void TearDown() override { close(master); close(slave); }

  Bytes receive(size_t count) {
    Bytes result(count);
    for (size_t n = 0; n < count;) {
      pollfd fd{master, POLLIN, 0};
      if (poll(&fd, 1, 100) != 1) return {};
      const auto got = read(master, result.data() + n, count - n);
      if (got <= 0) return {};
      n += got;
    }
    return result;
  }
};

TEST_F(Pty, ReadOnlyIsDefaultAndNeverWritesAtStartup) {
  EXPECT_THROW(Serial(""), std::invalid_argument);
  Serial serial(path);
  EXPECT_THROW(serial.power(1, true), std::logic_error);
  EXPECT_THROW(serial.move(2, 500, 100), std::logic_error);
  EXPECT_TRUE(receive(1).empty());
  EXPECT_THROW(Serial duplicate(path), std::system_error);
}

TEST_F(Pty, ExplicitWritesUseOriginalWireFormat) {
  Serial serial(path, true);
  serial.power(1, true);
  EXPECT_EQ(receive(7), (Bytes{0x55, 0x55, 1, 4, 31, 1, 0xda}));
  serial.move(2, 500, 100);
  EXPECT_EQ(receive(10), (Bytes{0x55, 0x55, 2, 7, 1, 0xf4, 1, 100, 0, 0x9c}));
  serial.power(1, false);
  EXPECT_EQ(receive(7), (Bytes{0x55, 0x55, 1, 4, 31, 0, 0xdb}));
  EXPECT_THROW(serial.move(2, 1001, 33), std::invalid_argument);
}

TEST_F(Pty, SplitReplyAndStalePartialTimeout) {
  Serial serial(path);
  const Bytes reply = packet(3, 28, {0xf4, 1});
  ASSERT_EQ(write(master, reply.data(), 8), 8);
  EXPECT_FALSE(serial.position(3));
  EXPECT_EQ(receive(6), packet(3, 28));
  std::thread device([&]() {
    ASSERT_EQ(receive(6), packet(3, 28));
    ASSERT_EQ(write(master, reply.data(), 3), 3);
    std::this_thread::sleep_for(1ms);
    ASSERT_EQ(write(master, reply.data() + 3, 5), 5);
    ASSERT_EQ(receive(6), packet(3, 28));
    ASSERT_EQ(write(master, reply.data(), 7), 7);
  });
  EXPECT_EQ(serial.position(3), 500);
  EXPECT_FALSE(serial.position(3));
  device.join();
}

}  // namespace servo

namespace servo {
TEST(Sync, EarlyLateAndDisconnected) {
  TargetSchedule schedule;
  const auto t = Clock::time_point{} + 1s;
  const auto p = TargetSchedule::period;
  const auto relaxed = TargetSchedule::relaxed;
  ASSERT_TRUE(schedule.due(t, false));
  EXPECT_FALSE(schedule.due(t + p - 1ns, true));
  EXPECT_TRUE(schedule.due(t + p, true));
  EXPECT_FALSE(schedule.due(t + 2*p, false));
  const auto late = t + 2*p + 4ms;
  EXPECT_TRUE(schedule.due(late, true));
  EXPECT_FALSE(schedule.due(late + p - 1ns, true));
  EXPECT_FALSE(schedule.due(late + p, false));
  EXPECT_FALSE(schedule.due(late + relaxed - 1ns, false));
  EXPECT_TRUE(schedule.due(late + relaxed, false));
  EXPECT_TRUE(schedule.due(late + 500ms, false));
  EXPECT_TRUE(schedule.due(late + 500ms + p, false));
}

TEST(Sync, GridJitterNoBurstsOrCatchUp) {
  TargetSchedule schedule;
  const auto t = Clock::time_point{};
  int cycles = 0;
  for (int us = 0; us < 1000000; us += 200) {
    if (schedule.due(t + std::chrono::microseconds(us), true)) ++cycles;
  }
  EXPECT_EQ(cycles, 30);
  const auto late = t + 1200ms;
  EXPECT_TRUE(schedule.due(late, true));
  EXPECT_FALSE(schedule.due(late, true));
  EXPECT_FALSE(schedule.due(late + TargetSchedule::period - 1ns, true));
  EXPECT_TRUE(schedule.due(late + TargetSchedule::period, true));
}

TEST(Sync, PartialBatchSurvivesFallbackButCannotReplay) {
  Commands cmd(Board::forSide("left"));
  TargetSchedule schedule;
  const auto t = Clock::time_point{};
  const auto p = TargetSchedule::period;
  std::vector<double> q(10);
  q[0] = 1;
  cmd.accept(0, q, t);
  cmd.accept(1, q, t);
  EXPECT_FALSE(cmd.ready(t));
  EXPECT_TRUE(schedule.due(t, cmd.ready(t)));
  EXPECT_EQ(cmd.take(t), Commands::Action::None);
  cmd.accept(2, q, t + 1ms);
  EXPECT_TRUE(cmd.ready(t + 1ms));
  EXPECT_FALSE(schedule.due(t + 1ms, true));
  EXPECT_TRUE(schedule.due(t + p, cmd.ready(t + p)));
  EXPECT_EQ(cmd.take(t + p), Commands::Action::Move);
  EXPECT_FALSE(cmd.ready(t + p));
  EXPECT_FALSE(schedule.due(t + 2*p, cmd.ready(t + 2*p)));
  cmd.accept(2, std::vector<double>(10), t + 2*p);
  for (int leg = 0; leg < 3; ++leg) cmd.accept(leg, q, t + 2*p);
  EXPECT_TRUE(schedule.due(t + 2*p, cmd.ready(t + 2*p)));
  EXPECT_EQ(cmd.take(t + 2*p), Commands::Action::Unload);
  EXPECT_EQ(cmd.take(t + 2*p), Commands::Action::None);
}

TEST(Sync, IncompleteOrExpiredTripletCannotTrigger) {
  Commands cmd(Board::forSide("right"));
  std::vector<double> data(10);
  data[0] = 1;
  const auto t = Clock::time_point{};
  cmd.accept(0, data, t);
  cmd.accept(1, data, t + 50ms);
  cmd.accept(2, data, t + 100ms);
  EXPECT_TRUE(cmd.ready(t + kMaxAge));
  EXPECT_FALSE(cmd.ready(t + kMaxAge + 1ns));
  EXPECT_EQ(cmd.take(t + kMaxAge + 1ns), Commands::Action::None);
  cmd.accept(0, data, t + 101ms);
  EXPECT_EQ(cmd.take(t + 101ms), Commands::Action::Move);
}
}  // namespace servo
