// approach defaults to legacy fake/RTK navigation; opt-in visual guidance is
// a coarse YOLO approach.  With ~tag_guidance_enabled it hands off to AprilTag
// guidance (tag_guidance.h: align, advance, short blind finish) and sets
// ready_for_climb only after it completes; without it the visual branch never
// sets ready_for_climb.
//
// 双分支（~approach_fake 开关，默认 true）：
// - 假实现（导航栈未就绪时用）：跳过 control_source 门控，Running 保持
//   ~approach_fake_duration_s（默认 5.0s）后返回成功——用于行为树整链联调。
// - 真实实现（~approach_fake:=false）：导航快照驱动的自动接近，
//   ready_for_climb 即成功。导航位姿输入经共享 SharedInputs。
#pragma once

#include "grasp_hexapod_bt_control/mode_base.h"
#include "grasp_hexapod_bt_control/tag_guidance.h"
#include "grasp_hexapod_bt_control/visual_guidance.h"

#include <ros/ros.h>

#include <string>

namespace grasp_hexapod_bt_control {
namespace modes {

class ApproachMode : public ModeBase {
 public:
  ApproachMode(ModeContext& ctx, const ModeTopics& topics);

  bool start(const JointAngles& q_cur, std::string& reason) override;
  std::optional<JointAngles> step(const ModeStepInput& input) override;
  std::optional<ModeOutcome> checkTerminal() override;
  void resume() override;
  void pause(const std::string& reason) override;
  bool onNodeHold(const std::string& reason) override;
  void onRunAllocated(uint64_t run) override;
  void onRunFinished(uint64_t run) override;

 private:
  bool fake_ = true;           // ~approach_fake（默认 true：假实现）
  double fake_duration_s_ = 5.0;
  double fake_started_at_ = 0.0;
  std::string control_source_;  // ~control_source（真实分支用）
  bool visual_enabled_ = false;
  VisualGuidance visual_{VisualGuidanceConfig()};
  bool tag_enabled_ = false;   // ~tag_guidance_enabled（仅在视觉分支内有效）
  TagGuidance tag_{TagGuidanceConfig()};
  ros::Subscriber tag_subscriber_;
  ros::Subscriber target_subscriber_;
  ros::Subscriber health_subscriber_;
  double failure_started_at_ = 0.0;
  bool handover_logged_ = false;  // one log line per run at the tag handover
  // ~tag_fallback_on_loss: per-frame arbitration "tag first, YOLO fallback
  // (until the coarse stop distance), else stop and wait".
  bool arbitrate_ = false;
  double wait_timeout_s_ = 5.0;     // ~approach_wait_timeout_s: stopped with no usable source
  double overall_timeout_s_ = 120.0;  // ~visual_approach_timeout_s, whole run
  double run_started_ = 0.0;
  double waiting_since_ = 0.0;
  double paused_at_ = 0.0;
  bool arb_failed_ = false;
  std::string arb_reason_;
  void arbFail(const std::string& reason);
  // 运行期订阅（~perception_on_demand:=true 时只在本模式 run 期间持有）。
  void acquireInputs();
  void releaseInputs();
  std::mutex inputs_mutex_;
  uint64_t inputs_run_ = 0;
  bool perception_on_demand_ = true;
};

}  // namespace modes
}  // namespace grasp_hexapod_bt_control
