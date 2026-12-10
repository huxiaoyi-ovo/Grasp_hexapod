// 行走跟踪守卫（WalkTrackingGuard）：只改 approach 步态的单帧限幅基准，
// 攀爬/回正不受影响；滞后舵机下不再截断；卡腿时判失步并把目标冻结在反馈附近。
#include "golden_helpers.h"

#include <gtest/gtest.h>

#include <deque>

namespace g = grasp_hexapod_control_cpp;
namespace t = grasp_hexapod_control_cpp::testing;

namespace {

constexpr double kDt = 1.0 / 30.0;

double maxAbs(const g::JointAngles& a, const g::JointAngles& b) {
  double m = 0.0;
  for (int leg = 0; leg < g::kLegCount; ++leg) {
    m = std::max(m, (a[leg] - b[leg]).cwiseAbs().maxCoeff());
  }
  return m;
}

// 纯延迟舵机：反馈 = delay 帧前发出的目标。
struct DelayedServo {
  explicit DelayedServo(const g::JointAngles& q0, int delay) {
    for (int i = 0; i < delay; ++i) queue.push_back(q0);
    current = q0;
  }
  void push(const g::JointAngles& q_des) {
    queue.push_back(q_des);
    current = queue.front();
    queue.pop_front();
  }
  std::deque<g::JointAngles> queue;
  g::JointAngles current;
};

struct WalkStats {
  int clip_frames = 0;
  int frames = 0;
  double max_lead = 0.0;
  bool fault = false;
  int fault_frame = -1;
  double lead_at_fault = 0.0;  // 失步帧：冻结目标与当帧反馈之差（全部关节）
  double stuck_gap = -1.0;     // 失步帧：出问题关节的冻结目标与反馈之差
};

// drift_leg/joint：从 drift_after 帧起该关节反馈以 drift_rate rad/帧 持续偏离
// （模拟舵机掉电/打滑后承重腿塌下去），用于验证失步判定。
WalkStats walkWithDelay(bool guard, int delay, double seconds, int stuck_leg = -1,
                        int stuck_joint = -1, int stuck_after = -1,
                        g::GraspController* out = nullptr, double drift_rate = 0.0) {
  g::GraspController local(kDt, false, false, t::goldenPaths());
  g::GraspController& controller = out != nullptr ? *out : local;
  controller.walk_guard.enabled = guard;
  g::JointAngles q = g::makeQStand();
  controller.resetToStand(q);
  DelayedServo servo(q, delay);
  const Eigen::Vector4d zero = Eigen::Vector4d::Zero();
  for (int k = 0; k < static_cast<int>(2.5 / kDt); ++k) {
    servo.push(controller.update(servo.current, zero));
  }
  WalkStats stats;
  double stuck_value = 0.0;
  const int frames = static_cast<int>(seconds / kDt);
  for (int k = 0; k < frames; ++k) {
    g::JointAngles q_cur = servo.current;
    if (stuck_leg >= 0 && k >= stuck_after) {
      if (k == stuck_after) stuck_value = q_cur[stuck_leg][stuck_joint];
      stuck_value += drift_rate;
      q_cur[stuck_leg][stuck_joint] = stuck_value;
    }
    const g::JointAngles q_des =
        controller.update(q_cur, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0));
    if (!stats.fault) {
      // 失步后反馈仍在本测试里人为漂移，只统计失步之前（含失步帧）的领先量。
      stats.max_lead = std::max(stats.max_lead, maxAbs(q_des, q_cur));
    }
    stats.clip_frames += controller.last_update_velocity_limit_clip_count > 0 ? 1 : 0;
    ++stats.frames;
    if (controller.walk_guard_fault && !stats.fault) {
      stats.fault = true;
      stats.fault_frame = k;
      stats.lead_at_fault = maxAbs(q_des, q_cur);
      if (stuck_leg >= 0) {
        stats.stuck_gap = std::abs(q_des[stuck_leg][stuck_joint] - q_cur[stuck_leg][stuck_joint]);
      }
    }
    servo.push(q_des);
    if (stuck_leg >= 0 && k >= stuck_after) {
      servo.current[stuck_leg][stuck_joint] = stuck_value;
    }
  }
  return stats;
}

}  // namespace

TEST(WalkGuard, DelayedServoNoLongerClipsAndNeverFaults) {
  // 4 帧（133 ms）纯延迟：旧限幅几乎每帧截断，守卫开启后基本不截、无失步。
  const WalkStats old_clip = walkWithDelay(false, 4, 8.0);
  const WalkStats guarded = walkWithDelay(true, 4, 8.0);
  EXPECT_GT(old_clip.clip_frames, old_clip.frames * 9 / 10);
  // 守卫只剩"相对上一帧目标 4 rad/s"的平滑限幅（规划自身的瞬时尖峰）。
  EXPECT_LT(guarded.clip_frames, old_clip.clip_frames / 2);
  EXPECT_FALSE(guarded.fault);
  const g::GraspController reference(kDt, false, false, t::goldenPaths());
  EXPECT_LE(guarded.max_lead, reference.walk_guard.envelope + 1e-9);
}

TEST(WalkGuard, AnyServoDelayUpTo267msNeverFaults) {
  // 实际延迟未知且会抖动：1–8 帧纯延迟、0.10/0.20 m/s 都不得误判失步。
  for (int delay = 1; delay <= 8; ++delay) {
    for (int k = 0; k < 2; ++k) {
      g::GraspController controller(kDt, false, false, t::goldenPaths());
      controller.walk_guard.enabled = true;
      g::JointAngles q = g::makeQStand();
      controller.resetToStand(q);
      DelayedServo servo(q, delay);
      for (int i = 0; i < 75; ++i) {
        servo.push(controller.update(servo.current, Eigen::Vector4d::Zero()));
      }
      const Eigen::Vector4d walk(0.0, k == 0 ? 0.10 : 0.20, 0.0, 0.0);
      for (int i = 0; i < 300; ++i) {
        servo.push(controller.update(servo.current, walk));
        ASSERT_FALSE(controller.walk_guard_fault) << "delay " << delay << " speed " << walk[1];
      }
    }
  }
}

TEST(WalkGuard, StuckHipOrKneeFaultsAndReleases) {
  // 单关节卡死（腿被挡住）：卡死检测在 ~1 s 内判失步，卡住的关节冻结在反馈处（不再顶）。
  for (int leg : {0, 4}) {
    for (int joint : {0, 1}) {
      g::GraspController controller(kDt, false, false, t::goldenPaths());
      const WalkStats stats = walkWithDelay(true, 4, 8.0, leg, joint, /*after=*/90, &controller);
      ASSERT_TRUE(stats.fault) << "leg " << leg << " joint " << joint;
      EXPECT_LT(stats.fault_frame - 90, 45) << "leg " << leg << " joint " << joint;
      EXPECT_LE(stats.max_lead, controller.walk_guard.envelope + 1e-9);
      EXPECT_LT(stats.stuck_gap, 1e-9) << "leg " << leg << " joint " << joint;
    }
  }
}

TEST(WalkGuard, StaticStallTripsLagFaultQuickly) {
  // 反馈固定不动（卡死）时，延迟对齐判据（|q_cur - q_des[k-lag]| > fault_error 连续
  // fault_frames 帧）必须在 15 帧（0.5 s）内触发：目标被包络钳在反馈 ±envelope 内，
  // fault_error 必须 < envelope，否则严格 ">" 永假，只能等 ~1 s 的卡死窗口判据。
  const int leg = 0, joint = 2, after = 98;  // 起步后在摆动相中固定的关节（新 9 帧 / 旧 26 帧）
  {
    g::GraspController controller(kDt, false, false, t::goldenPaths());
    ASSERT_LT(controller.walk_guard.fault_error, controller.walk_guard.envelope);
    const WalkStats stats = walkWithDelay(true, 4, 8.0, leg, joint, after, &controller);
    ASSERT_TRUE(stats.fault);
    EXPECT_GE(stats.fault_frame, after);
    EXPECT_LE(stats.fault_frame - after, 15);
  }
  {
    // 对照：fault_error == envelope（旧默认 0.40）时延迟对齐判据不可能触发，晚于 15 帧才失步。
    g::GraspController controller(kDt, false, false, t::goldenPaths());
    controller.walk_guard.fault_error = controller.walk_guard.envelope;
    const WalkStats stats = walkWithDelay(true, 4, 8.0, leg, joint, after, &controller);
    EXPECT_TRUE(!stats.fault || stats.fault_frame - after > 15);
  }
}

TEST(WalkGuard, HoldPauseThenResumeDoesNotFault) {
  // 壳层 HOLD 租约：update 暂停 20 帧（舵机追上冻结目标），恢复时清历史后继续走，不误报。
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  controller.walk_guard.enabled = true;
  g::JointAngles q = g::makeQStand();
  controller.resetToStand(q);
  DelayedServo servo(q, 4);
  const Eigen::Vector4d walk(0.0, 0.20, 0.0, 0.0);
  for (int k = 0; k < 75; ++k) servo.push(controller.update(servo.current, Eigen::Vector4d::Zero()));
  for (int k = 0; k < 100; ++k) servo.push(controller.update(servo.current, walk));
  const g::JointAngles held = controller.q_des;
  for (int k = 0; k < 20; ++k) servo.push(held);
  controller.clearWalkGuardHistory();
  for (int k = 0; k < 150; ++k) {
    servo.push(controller.update(servo.current, walk));
    ASSERT_FALSE(controller.walk_guard_fault) << "frame " << k;
  }
}

TEST(WalkGuard, DivergingJointFaultsAndFreezesNearFeedback) {
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  const WalkStats stats = walkWithDelay(true, 4, 8.0, /*leg=*/5, /*joint=*/1,
                                        /*after=*/90, &controller, /*drift=*/0.03);
  ASSERT_TRUE(stats.fault);
  EXPECT_LT(stats.fault_frame - 90, 45) << "fault should latch within 1.5 s";
  EXPECT_LE(stats.max_lead, controller.walk_guard.envelope + 1e-9);
  // 冻结后：目标不再变化；再次 update 仍返回同一目标。
  const g::JointAngles frozen = controller.q_des;
  // 冻结瞬间：偏离的关节冻结在反馈处；其余关节停在上一帧目标（不超过包络）。
  EXPECT_LT(stats.stuck_gap, 1e-9);
  EXPECT_LE(stats.lead_at_fault, controller.walk_guard.envelope + 1e-9);
  const g::JointAngles again =
      controller.update(frozen, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0));
  EXPECT_EQ(maxAbs(frozen, again), 0.0);
  // 切模式/回正清除失步。
  controller.setMode(g::GraspController::kApproach);
  EXPECT_FALSE(controller.walk_guard_fault);
}

TEST(WalkGuard, ResetAndClimbAreUnchanged) {
  // 回正 + 攀爬整链：守卫开/关逐帧完全一致（守卫只作用于 approach 步态帧）。
  for (int pass = 0; pass < 2; ++pass) {
    g::GraspController off(kDt, false, false, t::goldenPaths());
    g::GraspController on(kDt, false, false, t::goldenPaths());
    on.walk_guard.enabled = true;
    g::JointAngles q_off = g::makeQClimbPrep();
    g::JointAngles q_on = q_off;
    if (pass == 0) {
      g::JointAngles start = g::makeQStand();
      start[2][1] += 0.2;
      off.resetToStand(start);
      on.resetToStand(start);
      q_off = q_on = start;
    } else {
      g::ClimbCompactConfig config = g::loadClimbCompact(t::goldenPaths().climb_compact_json);
      config = g::selectCompactClimbSide(config, "left");
      off.enterClimb(q_off, config, 0, std::nullopt, true);
      on.enterClimb(q_on, config, 0, std::nullopt, true);
    }
    const int frames = pass == 0 ? 75 : 3000;
    for (int k = 0; k < frames; ++k) {
      q_off = off.update(q_off, Eigen::Vector4d::Zero());
      q_on = on.update(q_on, Eigen::Vector4d::Zero());
      ASSERT_EQ(maxAbs(q_off, q_on), 0.0) << "pass " << pass << " frame " << k;
    }
  }
}
