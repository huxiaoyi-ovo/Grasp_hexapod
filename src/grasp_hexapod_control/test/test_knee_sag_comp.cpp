// 支撑腿膝关节下垂前馈（ApproachMode::KneeSagComp）：默认关闭逐位不变；
// 开启后幅值/变化率有界、中腿支撑幅值与标定一致、摆动腿为零、不影响规划状态。
#include <algorithm>
#include "golden_helpers.h"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace g = grasp_hexapod_control_cpp;
namespace t = grasp_hexapod_control_cpp::testing;

namespace {

constexpr double kDt = 1.0 / 30.0;
// resetToStand 之后控制器先走回正（reset_active），约 2.5 s 内步态不动；先空跑过它。
constexpr int kWarmupFrames = 80;

struct Frame {
  g::JointAngles q;
  g::FootPositions foot_desired_base;
  std::array<double, 6> offset;
  std::array<bool, 6> stance;
  bool transfer_active;
  bool gait_started;
};

void configure(g::GraspController* controller, bool enabled, double gain, double ref_deg) {
  controller->approach_mode.knee_sag_comp.enabled = enabled;
  controller->approach_mode.knee_sag_comp.gain = gain;
  controller->approach_mode.knee_sag_comp.ref_deg = ref_deg;
}

// q_cur 取上一帧输出。
void run(g::GraspController* controller, g::JointAngles* q, const Eigen::Vector4d& command,
         int frames, std::vector<Frame>* log) {
  for (int k = 0; k < frames; ++k) {
    *q = controller->update(*q, command);
    Frame frame;
    frame.q = *q;
    frame.foot_desired_base = controller->foot_desired_base;
    frame.offset = controller->approach_mode.kneeSagOffset();
    frame.stance = controller->approach_mode.stanceMask();
    frame.transfer_active = controller->approach_mode.transfer_active_;
    frame.gait_started = controller->approach_mode.gait_started;
    log->push_back(frame);
  }
}

std::vector<Frame> runSequence(g::GraspController* controller) {
  g::JointAngles q = g::makeQStand();
  controller->resetToStand(q);
  std::vector<Frame> log;
  run(controller, &q, Eigen::Vector4d::Zero(), kWarmupFrames, &log);
  log.clear();
  run(controller, &q, Eigen::Vector4d(0.20, 0.0, 0.0, 0.0), 60, &log);
  run(controller, &q, Eigen::Vector4d(0.0, 0.20, 0.0, 0.5), 30, &log);
  run(controller, &q, Eigen::Vector4d::Zero(), 40, &log);
  return log;
}

bool jointsEqual(const g::JointAngles& a, const g::JointAngles& b) {
  for (int leg = 0; leg < g::kLegCount; ++leg) {
    if (!(a[leg].array() == b[leg].array()).all()) return false;
  }
  return true;
}

bool feetEqual(const g::FootPositions& a, const g::FootPositions& b) {
  for (int leg = 0; leg < g::kLegCount; ++leg) {
    if (!(a[leg].array() == b[leg].array()).all()) return false;
  }
  return true;
}

}  // namespace

TEST(KneeSagComp, DisabledIsBitIdentical) {
  g::GraspController plain(kDt, false, false, t::goldenPaths());
  g::GraspController explicit_off(kDt, false, false, t::goldenPaths());
  configure(&explicit_off, false, 0.9, 5.0);
  const std::vector<Frame> a = runSequence(&plain);
  const std::vector<Frame> b = runSequence(&explicit_off);
  ASSERT_EQ(a.size(), b.size());
  for (std::size_t k = 0; k < a.size(); ++k) {
    EXPECT_TRUE(jointsEqual(a[k].q, b[k].q)) << "frame " << k;
    for (int leg = 0; leg < g::kLegCount; ++leg) {
      EXPECT_EQ(a[k].offset[leg], 0.0);
      EXPECT_EQ(b[k].offset[leg], 0.0);
    }
  }
}

TEST(KneeSagComp, EnabledBoundsAndRate) {
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  configure(&controller, true, 0.5, 3.0);
  const auto& comp = controller.approach_mode.knee_sag_comp;
  const std::vector<Frame> log = runSequence(&controller);
  std::array<double, 6> previous{};
  double peak = 0.0;
  for (std::size_t k = 0; k < log.size(); ++k) {
    for (int leg = 0; leg < g::kLegCount; ++leg) {
      EXPECT_LE(std::abs(log[k].offset[leg]), comp.max_rad + 1e-12) << "frame " << k;
      EXPECT_LE(std::abs(log[k].offset[leg] - previous[leg]), comp.max_step_rad + 1e-12)
          << "frame " << k << " leg " << leg;
      previous[leg] = log[k].offset[leg];
      peak = std::max(peak, std::abs(log[k].offset[leg]));
    }
  }
  EXPECT_GT(peak, 1e-3);
}

TEST(KneeSagComp, StanceMidLegMagnitude) {
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  configure(&controller, true, 0.5, 3.0);
  g::JointAngles q = g::makeQStand();
  controller.resetToStand(q);
  std::vector<Frame> log;
  run(&controller, &q, Eigen::Vector4d::Zero(), kWarmupFrames, &log);
  log.clear();
  run(&controller, &q, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0), 160, &log);
  const double nominal =
      controller.approach_mode.knee_sag_comp.gain * 3.0 * M_PI / 180.0;
  std::array<int, 6> swing_frames{};
  int checked_mid = 0;
  int checked_swing = 0;
  double min_ratio = 1e9;
  double max_ratio = 0.0;
  for (std::size_t k = 0; k < log.size(); ++k) {
    const Frame& frame = log[k];
    for (int leg = 0; leg < g::kLegCount; ++leg) {
      swing_frames[leg] = (frame.gait_started && !frame.transfer_active && !frame.stance[leg] &&
                           !(k > 0 && log[k - 1].transfer_active))
                              ? swing_frames[leg] + 1
                              : 0;
    }
    // frame.transfer_active 是本帧更新后的状态；上一帧末为真说明本帧是交接帧（六腿支撑）。
    const bool transfer_frame = k > 0 && log[k - 1].transfer_active;
    if (k < 40 || !frame.gait_started || frame.transfer_active || transfer_frame) continue;
    for (int leg : {2, 5}) {
      if (frame.stance[leg]) {
        const double ratio = std::abs(frame.offset[leg]) / nominal;
        min_ratio = std::min(min_ratio, ratio);
        max_ratio = std::max(max_ratio, ratio);
        EXPECT_GE(ratio, 0.6) << "frame " << k << " leg " << leg;
        EXPECT_LE(ratio, 1.4) << "frame " << k << " leg " << leg;
        ++checked_mid;
      }
    }
    for (int leg = 0; leg < g::kLegCount; ++leg) {
      if (!frame.stance[leg] && swing_frames[leg] >= 2) {
        EXPECT_EQ(frame.offset[leg], 0.0) << "frame " << k << " leg " << leg;
        ++checked_swing;
      }
    }
  }
  EXPECT_GT(checked_mid, 20);
  EXPECT_GT(checked_swing, 20);
  std::cout << "mid ratio range [" << min_ratio << ", " << max_ratio << "] over "
            << checked_mid << " samples\n";
}

TEST(KneeSagComp, CompensationLowersStanceFoot) {
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  configure(&controller, true, 0.5, 3.0);
  g::JointAngles q = g::makeQStand();
  controller.resetToStand(q);
  std::vector<Frame> log;
  run(&controller, &q, Eigen::Vector4d::Zero(), kWarmupFrames + 60, &log);
  const std::array<double, 6>& offset = controller.approach_mode.kneeSagOffset();
  for (int leg = 0; leg < g::kLegCount; ++leg) {
    EXPECT_GT(std::abs(offset[leg]), 1e-4) << "leg " << leg;
    g::Vector3d q_raw = q[leg];
    q_raw[1] -= offset[leg];
    const g::Vector3d with_comp = controller.kinematic.forwardLeg(leg, q[leg]);
    const g::Vector3d without = controller.kinematic.forwardLeg(leg, q_raw);
    // 髋系与 base 系 z 轴同向（站立足端 z<0）。
    EXPECT_LT(with_comp.z(), without.z()) << "leg " << leg << " with=" << with_comp.z()
                                          << " without=" << without.z();
    std::cout << "leg " << leg << " offset " << offset[leg] * 180.0 / M_PI << " deg dz "
              << (with_comp.z() - without.z()) * 1000.0 << " mm\n";
  }
}

TEST(KneeSagComp, PlanningUnaffected) {
  g::GraspController off(kDt, false, false, t::goldenPaths());
  g::GraspController on(kDt, false, false, t::goldenPaths());
  configure(&on, true, 0.5, 3.0);
  const std::vector<Frame> a = runSequence(&off);
  const std::vector<Frame> b = runSequence(&on);
  ASSERT_EQ(a.size(), b.size());
  // 补偿不写入规划状态；但 planSwing 以上一帧 q_des（含补偿）作摆动起点 IK 初值，
  // IK 在 1e-10 容差内收敛到略不同的解，规划足端只有 ~1e-11 m 量级差异（实测 5.9e-12 m）。
  double worst = 0.0;
  for (std::size_t k = 0; k < a.size(); ++k) {
    for (int leg = 0; leg < g::kLegCount; ++leg) {
      worst = std::max(worst,
                       (a[k].foot_desired_base[leg] - b[k].foot_desired_base[leg]).cwiseAbs().maxCoeff());
    }
  }
  EXPECT_LT(worst, 1e-9);
}

// 回正打断步态后再起步：补偿只叠加一次，开/关两台控制器的膝关节差不超过 max_rad，
// 其余关节只有 IK 初值导致的数值差。
TEST(KneeSagComp, ResetMidWalkDoesNotStackOffset) {
  g::GraspController off(kDt, false, false, t::goldenPaths());
  g::GraspController on(kDt, false, false, t::goldenPaths());
  configure(&on, true, 0.5, 3.0);
  const double max_rad = on.approach_mode.knee_sag_comp.max_rad;
  for (g::GraspController* c : {&off, &on}) c->resetToStand(g::makeQStand());
  g::JointAngles q_off = g::makeQStand();
  g::JointAngles q_on = g::makeQStand();
  std::vector<Frame> log_off, log_on;
  const auto both = [&](const Eigen::Vector4d& command, int frames) {
    run(&off, &q_off, command, frames, &log_off);
    run(&on, &q_on, command, frames, &log_on);
  };
  both(Eigen::Vector4d::Zero(), kWarmupFrames);
  both(Eigen::Vector4d(0.20, 0.0, 0.0, 0.0), 25);
  off.resetToStand(q_off);
  on.resetToStand(q_on);
  both(Eigen::Vector4d::Zero(), kWarmupFrames);
  both(Eigen::Vector4d(0.0, 0.20, 0.0, 0.0), 40);
  both(Eigen::Vector4d::Zero(), 40);
  ASSERT_EQ(log_off.size(), log_on.size());
  double worst_knee = 0.0, worst_other = 0.0;
  for (std::size_t k = 0; k < log_on.size(); ++k) {
    for (int leg = 0; leg < g::kLegCount; ++leg) {
      worst_knee = std::max(worst_knee, std::abs(log_on[k].q[leg][1] - log_off[k].q[leg][1]));
      worst_other = std::max({worst_other, std::abs(log_on[k].q[leg][0] - log_off[k].q[leg][0]),
                              std::abs(log_on[k].q[leg][2] - log_off[k].q[leg][2])});
    }
  }
  EXPECT_LE(worst_knee, max_rad + 1e-6);
  EXPECT_LT(worst_other, 1e-6);
}

// setMode 清零补偿量：攀爬/对接切换不能把行走补偿带进别的模式，再切回时从零开始。
TEST(KneeSagComp, SetModeClearsOffset) {
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  configure(&controller, true, 0.5, 3.0);
  g::JointAngles q = g::makeQStand();
  controller.resetToStand(q);
  std::vector<Frame> log;
  run(&controller, &q, Eigen::Vector4d::Zero(), kWarmupFrames + 60, &log);
  double peak = 0.0;
  for (double value : controller.approach_mode.kneeSagOffset()) {
    peak = std::max(peak, std::abs(value));
  }
  ASSERT_GT(peak, 1e-3);
  controller.setMode(g::GraspController::kClimb);
  for (double value : controller.approach_mode.kneeSagOffset()) EXPECT_EQ(value, 0.0);
  controller.setMode(g::GraspController::kApproach);
  for (double value : controller.approach_mode.kneeSagOffset()) EXPECT_EQ(value, 0.0);
}

// setMode 必须同时丢弃"上一帧覆盖"：行走中切出再切回 approach，若第一帧被拒绝，
// 重复发出的应是当时的 q_des，而不是切出前的旧行走姿态。
TEST(KneeSagComp, SetModeDropsStaleOverride) {
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  configure(&controller, true, 0.5, 3.0);
  g::JointAngles q = g::makeQStand();
  controller.resetToStand(q);
  std::vector<Frame> log;
  run(&controller, &q, Eigen::Vector4d::Zero(), kWarmupFrames, &log);
  run(&controller, &q, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0), 40, &log);
  ASSERT_TRUE(controller.approach_mode.gait_started);
  const g::JointAngles stale = controller.q_des;  // 切出前的行走姿态（last override 有效）
  for (int leg = 0; leg < g::kLegCount; ++leg) {
    ASSERT_TRUE(controller.joint_override[leg].has_value()) << "leg " << leg;
  }
  controller.setMode(g::GraspController::kClimb);
  controller.setMode(g::GraspController::kApproach);
  // 切回后 q_des 与旧行走姿态不同（例如期间别的模式推进过）。
  const g::JointAngles hold = g::makeQStand();
  controller.q_des = hold;
  ASSERT_GT(std::abs(stale[0][0] - hold[0][0]) + std::abs(stale[0][1] - hold[0][1]) +
                std::abs(stale[2][1] - hold[2][1]) + std::abs(stale[3][1] - hold[3][1]),
            1e-3);
  // 第一帧即被拒绝（pv 边界不足 3 点，commitCandidate 返回 false）。
  controller.approach_mode.approach_plan.active = true;
  g::NavigationState navigation;
  navigation.valid = true;
  navigation.landing_confirmed = true;
  controller.update(stale, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0), &navigation);
  ASSERT_TRUE(controller.approach_mode.approach_plan.failed);
  double stale_distance = 0.0;
  for (int leg = 0; leg < g::kLegCount; ++leg) {
    if (!controller.joint_override[leg].has_value()) continue;
    EXPECT_TRUE((controller.joint_override[leg]->array() == hold[leg].array()).all())
        << "leg " << leg << " override must be the q_des at switch-back, not the stale walk pose";
    stale_distance = std::max(stale_distance,
                              (*controller.joint_override[leg] - stale[leg]).cwiseAbs().maxCoeff());
  }
  EXPECT_GT(stale_distance, 1e-3);
}

// 提交被拒绝的帧（这里用已失败的导航守卫：pv 边界不足 3 点，commitCandidate 返回 false）
// 重复发出上一帧目标，补偿量必须保持不变，而不是继续向新目标推进。
TEST(KneeSagComp, RejectedFrameHoldsOffset) {
  // 每个起点都测：任一帧起被拒绝，其后各帧补偿量与足端目标都不再变化。
  for (int attempt = 0; attempt < 12; ++attempt) {
    g::GraspController probe(kDt, false, false, t::goldenPaths());
    configure(&probe, true, 0.5, 3.0);
    g::JointAngles q_probe = g::makeQStand();
    probe.resetToStand(q_probe);
    std::vector<Frame> probe_log;
    run(&probe, &q_probe, Eigen::Vector4d::Zero(), kWarmupFrames, &probe_log);
    run(&probe, &q_probe, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0), 10 + attempt * 3, &probe_log);
    ASSERT_TRUE(probe.approach_mode.gait_started);
    const std::array<double, 6> before = probe.approach_mode.kneeSagOffset();
    const g::FootPositions feet_before = probe.foot_desired_base;
    probe.approach_mode.approach_plan.active = true;
    g::NavigationState navigation;
    navigation.valid = true;
    navigation.landing_confirmed = true;
    std::vector<Frame> rejected;
    for (int k = 0; k < 6; ++k) {
      q_probe = probe.update(q_probe, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0), &navigation);
      Frame frame;
      frame.offset = probe.approach_mode.kneeSagOffset();
      frame.foot_desired_base = probe.foot_desired_base;
      rejected.push_back(frame);
    }
    ASSERT_TRUE(probe.approach_mode.approach_plan.failed) << "attempt " << attempt;
    for (const Frame& frame : rejected) {
      EXPECT_TRUE(feetEqual(frame.foot_desired_base, feet_before)) << "attempt " << attempt;
      for (int leg = 0; leg < g::kLegCount; ++leg) {
        EXPECT_EQ(frame.offset[leg], before[leg]) << "attempt " << attempt << " leg " << leg;
      }
    }
  }
}

// 步态时序 setter：统计起步后第一个完整周期内的摆动相帧数与交接帧数。
namespace {

struct TimingCount {
  int swing_frames;
  int transfer_frames;
};

TimingCount countFirstStep(g::GraspController* controller) {
  g::JointAngles q = g::makeQStand();
  controller->resetToStand(q);
  std::vector<Frame> log;
  run(controller, &q, Eigen::Vector4d::Zero(), kWarmupFrames, &log);
  log.clear();
  run(controller, &q, Eigen::Vector4d(0.0, 0.20, 0.0, 0.0), 80, &log);
  // 起步后第一组摆动：数连续的“有腿摆动且非交接”帧，再数其后的交接帧。
  int index = 0;
  const auto swinging = [&](const Frame& f) {
    if (!f.gait_started || f.transfer_active) return false;
    for (int leg = 0; leg < g::kLegCount; ++leg) {
      if (!f.stance[leg]) return true;
    }
    return false;
  };
  while (index < static_cast<int>(log.size()) && !swinging(log[index])) ++index;
  TimingCount count{0, 0};
  while (index < static_cast<int>(log.size()) && swinging(log[index])) {
    ++count.swing_frames;
    ++index;
  }
  // transfer_active 是本帧更新后的状态：摆动相最后一帧结束时置真（仍属摆动相），
  // 其后每个交接帧结束时仍为真，直到最后一个交接帧才清除。
  // 因此连续为真的帧数 T = 1（摆动末帧）+ (交接帧数 - 1) = 交接帧数。
  while (index < static_cast<int>(log.size()) && log[index].transfer_active) {
    ++count.transfer_frames;
    ++index;
  }
  if (count.transfer_frames > 0) ++count.swing_frames;  // 摆动末帧
  return count;
}

}  // namespace

TEST(KneeSagComp, GaitTimingSetter) {
  g::GraspController defaults(kDt, false, false, t::goldenPaths());
  const TimingCount base = countFirstStep(&defaults);
  EXPECT_EQ(base.swing_frames, 12);
  EXPECT_EQ(base.transfer_frames, 1);

  g::GraspController tuned(kDt, false, false, t::goldenPaths());
  EXPECT_TRUE(tuned.approach_mode.setGaitTiming(0.50, 2.0 / 30.0));
  const TimingCount slow = countFirstStep(&tuned);
  EXPECT_EQ(slow.swing_frames, 15);
  EXPECT_EQ(slow.transfer_frames, 2);

  // launch 默认 0.0333（四舍五入的 1/30 s）等价于 1 帧。
  g::GraspController rounded(kDt, false, false, t::goldenPaths());
  EXPECT_TRUE(rounded.approach_mode.setGaitTiming(0.40, 0.0333));
  const TimingCount rounded_count = countFirstStep(&rounded);
  EXPECT_EQ(rounded_count.swing_frames, 12);
  EXPECT_EQ(rounded_count.transfer_frames, 1);

  // 默认值显式设置等价于不设置。
  g::GraspController explicit_default(kDt, false, false, t::goldenPaths());
  EXPECT_TRUE(explicit_default.approach_mode.setGaitTiming(0.40, 1.0 / 30.0));
  const TimingCount same = countFirstStep(&explicit_default);
  EXPECT_EQ(same.swing_frames, 12);
  EXPECT_EQ(same.transfer_frames, 1);
}

TEST(KneeSagComp, GaitTimingSetterRejectsInvalid) {
  g::GraspController controller(kDt, false, false, t::goldenPaths());
  auto& mode = controller.approach_mode;
  EXPECT_FALSE(mode.setGaitTiming(0.29, 1.0 / 30.0));
  EXPECT_FALSE(mode.setGaitTiming(0.61, 1.0 / 30.0));
  EXPECT_FALSE(mode.setGaitTiming(0.40, 0.0));
  EXPECT_FALSE(mode.setGaitTiming(0.40, 0.11));
  EXPECT_FALSE(mode.setGaitTiming(0.40, 0.0332 - 0.0001));
  EXPECT_FALSE(mode.setGaitTiming(std::nan(""), 1.0 / 30.0));
  EXPECT_FALSE(mode.setGaitTiming(0.40, std::nan("")));
  // 非法调用不改动：仍是 12/1。
  const TimingCount unchanged = countFirstStep(&controller);
  EXPECT_EQ(unchanged.swing_frames, 12);
  EXPECT_EQ(unchanged.transfer_frames, 1);
  // 此时步态已起步：拒绝修改。
  ASSERT_TRUE(mode.gait_started);
  EXPECT_FALSE(mode.setGaitTiming(0.50, 2.0 / 30.0));
}
