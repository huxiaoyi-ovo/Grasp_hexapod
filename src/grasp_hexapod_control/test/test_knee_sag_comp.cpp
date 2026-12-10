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
