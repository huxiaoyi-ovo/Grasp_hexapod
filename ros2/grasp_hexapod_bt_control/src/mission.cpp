#include "grasp_hexapod_bt_control/mission.hpp"
#include <xiaolan_yolo_detection/msg/perception_status.hpp>
#include <xiaolan_yolo_detection/msg/tag_detection.hpp>
#include <xiaolan_yolo_detection/msg/xiaolan_target.hpp>

namespace bt {
using namespace guidance;
using Target = xiaolan_yolo_detection::msg::XiaolanTarget;
using Health = xiaolan_yolo_detection::msg::PerceptionStatus;
using Tag = xiaolan_yolo_detection::msg::TagDetection;

namespace {
TagGuidanceConfig loadTagGuidanceConfig(rclcpp::Node& p, bool enabled) {
  TagGuidanceConfig c;
  if (!enabled) return c;
  c.tag_id = setting(p, "tag_guidance_id", 0);
  c.confirm_frames = setting(p, "tag_handoff_confirm_frames", 5);
  c.handoff_max_z_m = setting(p, "tag_handoff_max_z_m", 0.0);
  c.max_yaw_jump_rad = setting(p, "tag_max_yaw_jump_rad", 0.0);
  c.max_age_s = setting(p, "tag_max_age_s", .25);
  c.expected_frame = p.get_parameter("visual_expected_target_frame").as_string();
  c.ref_x_m = setting(p, "tag_ref_x_m", 0.0);
  c.p0_z_m = setting(p, "tag_p0_z_m", 0.15);
  c.ref_yaw_rad = setting(p, "tag_ref_yaw_rad", 0.0);
  c.lateral_gain = setting(p, "tag_lateral_gain", .5);
  c.forward_gain = setting(p, "tag_forward_gain", .5);
  c.yaw_gain = setting(p, "tag_yaw_gain", .8);
  c.max_lateral_speed_m_s = setting(p, "tag_max_lateral_speed_m_s", .02);
  c.max_forward_speed_m_s = setting(p, "tag_max_forward_speed_m_s", .02);
  c.max_yaw_rate = setting(p, "tag_max_yaw_rate", .10);
  c.position_tolerance_m = setting(p, "tag_position_tolerance_m", .01);
  c.yaw_tolerance_rad = setting(p, "tag_yaw_tolerance_rad", .035);
  c.settle_s = setting(p, "tag_settle_s", .5);
  c.loss_timeout_s = setting(p, "tag_loss_timeout_s", 1.);
  c.align_timeout_s = setting(p, "tag_align_timeout_s", 60.);
  c.final_overshoot_m = setting(p, "tag_final_overshoot_m", .01);
  c.handover_loss_s = setting(p, "tag_handover_loss_s", .3);
  c.min_reliable_z_m = setting(p, "tag_min_reliable_z_m", 0.);
  c.max_blind_distance_m = setting(p, "tag_max_blind_distance_m", .25);
  c.blind_speed_m_s = setting(p, "tag_blind_speed_m_s", .015);
  c.heading_gain = setting(p, "tag_heading_gain", .8);
  c.max_heading_error_rad = setting(p, "tag_max_heading_error_rad", .087);
  c.odom_mismatch_m = setting(p, "tag_odom_mismatch_m", .03);
  c.blind_timeout_s = setting(p, "tag_blind_timeout_s", 30.);
  c.imu_yaw_sign = setting(p, "tag_imu_yaw_sign", 1.0);
  c.fallback_on_loss = setting(p, "tag_fallback_on_loss", false);
  return c;
}
const char* tagStateName(TagState state) {
  switch (state) {
    case TagState::Coarse: return "coarse";
    case TagState::Aligning: return "aligning";
    case TagState::Advancing: return "advancing";
    case TagState::Blind: return "blind";
    case TagState::Settling: return "settling";
    case TagState::Success: return "success";
    case TagState::Failed: return "failed";
  }
  return "?";
}
}  // namespace

Mission::Mission(rclcpp::Node& node, const Topics& topics, Controller& controller)
    : node_(node), controller_(controller), navigation_(node, topics),
      visual_(loadVisualGuidanceConfig(node)), tag_(loadTagGuidanceConfig(node, true)) {
  const std::string ns = node.get_namespace();
  const bool simulation = ns == "/hexapod_sim" || ns.rfind("/hexapod_sim/", 0) == 0;
  enable_climb_ = node.declare_parameter("enable_sim_climb", false) && simulation;
  if (enable_climb_) {
    reference_ = node.create_publisher<geometry_msgs::msg::PoseStamped>("grasp_hexapod/sim/climb_reference", 1);
    const std::string resolved = reference_->get_topic_name();
    if (resolved != ns + "/grasp_hexapod/sim/climb_reference")
      throw std::invalid_argument("simulated climb reference may not be remapped into control inputs");
    climb_template_ = controller.climb_mode.loadConfig("climb_front_v16_7.json");
  }
  if (node.declare_parameter("enable_sim_dock", false) && simulation)
    dock_ = std::make_unique<Dock>(node, topics, controller);
  visual_enabled_ = setting(node, "visual_guidance_enabled", true);
  tag_enabled_ = setting(node, "tag_guidance_enabled", true);
  arbitration_ = tag_enabled_ && node.get_parameter("tag_fallback_on_loss").as_bool();
  wait_timeout_ = setting(node, "approach_wait_timeout_s", 5.);
  approach_timeout_ = node.get_parameter("visual_approach_timeout_s").as_double();
  climb_timeout_ = node.declare_parameter("climb_timeout_s", 180.);
  dock_timeout_ = node.declare_parameter("dock_timeout_s", 120.);
  for (const auto limit : {wait_timeout_, approach_timeout_, climb_timeout_, dock_timeout_})
    if (!std::isfinite(limit) || limit <= 0.) throw std::invalid_argument("invalid mode timeout");
  if (visual_enabled_) subscribeVisual(topics);
  else navigation_.configure(controller, node.get_parameter("max_linear_speed").as_double(),
                             node.get_parameter("max_yaw_rate").as_double());
}

void Mission::subscribeVisual(const Topics& topics) {
  auto qos = rclcpp::SensorDataQoS().keep_last(1);
  for (const std::string name : {"spin_search", "approach"}) {
    vision_.push_back(node_.create_subscription<Target>(topics.get(name, "target"), qos,
        [this, name](Target::ConstSharedPtr m) {
          if (mode_ == name) visual_.cache({m->detected, m->x_target, m->z_target,
                                           seconds(m->header.stamp), m->header.frame_id});
        }));
    vision_.push_back(node_.create_subscription<Health>(topics.get(name, "perception_status"), qos,
        [this, name](Health::ConstSharedPtr m) {
          if (mode_ == name) visual_.cacheHealth({m->state, m->reason, m->header.frame_id,
              seconds(m->header.stamp), seconds(m->rgb_stamp), seconds(m->depth_stamp),
              m->detection_hz, m->depth_hz, m->target_hz, m->inference_ms});
        }));
  }
  if (tag_enabled_) vision_.push_back(node_.create_subscription<Tag>(
      topics.get("approach", "tag_detections"), qos, [this](Tag::ConstSharedPtr m) {
        if (mode_ != "approach" || m->id != tag_.tagId() || !std::isfinite(m->reprojection_error_px)
            || m->reprojection_error_px < 0 || m->reprojection_error_px > 2.) return;
        const auto& p = m->pose.position;
        const auto& q = m->pose.orientation;
        tag_.cache({m->id, p.x, p.y, p.z, q.x, q.y, q.z, q.w, seconds(m->header.stamp), m->header.frame_id});
      }));
}

std::string Mission::reject(const std::string& mode) const {
  if (mode == "climb" && !enable_climb_) return "climb disabled: enable_sim_climb under /hexapod_sim required";
  if (mode == "dock" && !dock_) return "dock disabled: enable_sim_dock under /hexapod_sim required";
  if (mode == "spin_search" && !visual_enabled_) return "spin_search requires visual guidance";
  return {};
}

void Mission::start(const std::string& mode, const JointAngles& q) {
  mode_ = mode;
  const auto rejection = reject(mode);
  if (!rejection.empty()) throw std::runtime_error(rejection);
  started_ = steadyNow();
  waiting_ = draining_ = 0.;
  failure_.clear();
  auto& c = controller_;
  c.mission.cancel("ROS 2 mission");
  if (mode == "dock") {
    dock_->start(q);
  } else if (mode == "climb") {
    navigation_.requireMonitorInputs(node_.now().seconds());
    if (c.mode != Controller::kApproach) throw std::runtime_error("home required before climb");
    route_ = core::selectCompactClimbSide(climb_template_.value(), "left");
    route_->settle_gate.max_foot_target_error_m = .04;
    prep_ = c.climbEntryNeedsPrep(q, *route_, 0);
    if (prep_) {
      std::string reason;
      if (!c.beginClimbPrep(q, &reason)) throw std::runtime_error("climb prep: " + reason);
    } else enterClimb(q);
  } else {
    c.abortClimb();
    c.exitDock(q);
    c.setMode(Controller::kApproach);
    c.approach_mode.cancelAutonomousApproach("ROS 2 approach");
    c.approach_mode.approach_plan.ready_for_climb = false;
    if (visual_enabled_) {
      const auto now = node_.now().seconds();
      visual_.begin(mode == "spin_search" ? VisualState::Searching : VisualState::Approaching, now);
      if (mode == "approach" && tag_enabled_) tag_.begin(now);
    } else {
      const auto snapshot = navigation_.snapshot(node_.now().seconds());
      if (!snapshot.valid) throw std::runtime_error("approach requires fresh pv_map poses and boundary");
      const auto plan = c.startAutonomousApproach(snapshot);
      if (plan.failed) throw std::runtime_error(plan.reason);
    }
  }
}

void Mission::enterClimb(const JointAngles& q) {
  // Numerical replay with the original feedback gates and shared 4 rad/s cap.
  // Limited to simulated namespaces by reject(). No device access in this node.
  route_->allow_front_hardware = true;
  controller_.enterClimb(q, route_, 0, std::nullopt, true);
  navigation_.startMonitor(node_.now().seconds(), controller_);
  start_plan_ = core::worldFromBase(controller_.climb_mode.base_pose.value());
  publishReference();
}

void Mission::publishReference() {
  if (!reference_ || !controller_.climb_mode.base_pose) return;
  const Eigen::Matrix4d relative = start_plan_.inverse() * core::worldFromBase(*controller_.climb_mode.base_pose);
  const Eigen::Quaterniond orientation(relative.block<3, 3>(0, 0));
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "climb_start";
  msg.header.stamp = node_.now();
  msg.pose.position.x = relative(0, 3);
  msg.pose.position.y = relative(1, 3);
  msg.pose.position.z = relative(2, 3);
  msg.pose.orientation.x = orientation.x();
  msg.pose.orientation.y = orientation.y();
  msg.pose.orientation.z = orientation.z();
  msg.pose.orientation.w = orientation.w();
  reference_->publish(msg);
}

Result Mission::climbStep(const JointAngles& q, JointAngles& target) {
  navigation_.requireMonitorInputs(node_.now().seconds());
  auto& c = controller_;
  if (prep_) {
    if (c.climb_prep_active) {
      target = c.update(q, Eigen::Vector4d::Zero());
      return {};
    }
    if (!c.climb_prep_posture_held) throw std::runtime_error("climb prep interrupted");
    prep_ = false;
    enterClimb(q);
  }
  target = c.update(q, Eigen::Vector4d::Zero());
  publishReference();
  const auto& climb = c.climb_mode;
  if (climb.state == core::ClimbState::Failed)
    return std::make_pair(false, climb.phase + ": " + climb.failure_reason);
  navigation_.monitor(node_.now().seconds(), c);
  if (climb.state == core::ClimbState::Done) return std::make_pair(true, "climb complete");
  if (climb.state != core::ClimbState::Running) throw std::runtime_error("climb unexpectedly stopped");
  return {};
}

Result Mission::visualStep(const JointAngles& q, JointAngles& target) {
  auto& c = controller_;
  auto& gait = c.approach_mode;
  const auto now = node_.now().seconds();
  const bool stopped = !gait.gait_started && !gait.transfer_active_;
  const bool search = mode_ == "spin_search";
  const bool tags = !search && tag_enabled_;
  const bool arbitrate = tags && arbitration_;
  Eigen::Vector4d v = Eigen::Vector4d::Zero();
  if (!search && steadyNow() - started_ > approach_timeout_) failure_ = "approach timeout";
  if (tags && failure_.empty()) {
    TagGuidanceInput input;
    input.gait_started = gait.gait_started;
    input.transfer_active = gait.transfer_active_;
    input.stance_mask = gait.stanceMask();
    input.feet_base = c.kinematic.forwardBase(q);
    input.feet_valid = true;
    input.imu_valid = navigation_.imuValid(now);
    input.imu_yaw = input.imu_valid ? navigation_.yaw() : 0.;
    v = tag_.update(now, input);
    if (tag_.state() == TagState::Failed) failure_ = tag_.reason();
    if (tag_.handedOff()) waiting_ = 0.;
  }
  const bool handed_off = tags && tag_.handedOff();
  if (!handed_off && failure_.empty()) {
    if (arbitrate && (tag_.takeReverted() || visual_.state() == VisualState::Failed))
      visual_.begin(VisualState::Approaching, now);
    v = visual_.update(now, stopped);
    visual_.report(now, mode_, v, stopped);
    if (arbitrate) {
      if (visual_.state() == VisualState::Approaching && visual_.targetRecent(now, .5)) waiting_ = 0.;
      else if (!waiting_) waiting_ = steadyNow();
      else if (steadyNow() - waiting_ > wait_timeout_) failure_ = "no usable YOLO or tag";
    } else if (visual_.state() == VisualState::Failed) failure_ = visual_.reason();
  }
  if (!failure_.empty()) {
    v.setZero();
    if (!draining_) draining_ = steadyNow();
  }
  target = c.update(q, v);
  const bool drained = !gait.gait_started && !gait.transfer_active_;
  if (!failure_.empty()) {
    if (drained || steadyNow() - draining_ >= 3.)
      return std::make_pair(false, failure_ + (drained ? "" : " (zero-drain timeout)"));
  } else if (drained && handed_off && tag_.state() == TagState::Success) {
    gait.approach_plan.ready_for_climb = true;
    return std::make_pair(true, "tag alignment complete: ready for climb");
  } else if (drained && !handed_off && !arbitrate && visual_.state() == VisualState::Success) {
    if (tags) return std::make_pair(false, "coarse stop without tag handoff");
    return std::make_pair(true, search ? "visual lock complete" : "coarse approach complete");
  }
  return {};
}

Result Mission::step(const JointAngles& q, JointAngles& target) {
  const double elapsed = steadyNow() - started_;
  if (mode_ == "climb") {
    if (elapsed > climb_timeout_) throw std::runtime_error(phase() + " timeout");
    return climbStep(q, target);
  }
  if (mode_ == "dock") {
    if (elapsed > dock_timeout_) throw std::runtime_error(phase() + " timeout");
    return dock_->step(q, target);
  }
  if (visual_enabled_) return visualStep(q, target);
  const auto poses = navigation_.snapshot(node_.now().seconds());
  if (!poses.valid || elapsed > approach_timeout_) throw std::runtime_error("pv_map unavailable or timed out");
  target = controller_.update(q, Eigen::Vector4d::Zero(), &poses);
  const auto& gait = controller_.approach_mode;
  if (gait.approach_plan.failed) return std::make_pair(false, gait.approach_plan.reason);
  if (gait.approach_plan.ready_for_climb && !gait.gait_started && !gait.transfer_active_)
    return std::make_pair(true, "navigation approach complete");
  return {};
}

std::string Mission::phase() const {
  if (mode_ == "climb") return prep_ ? "climb:prep" : "climb:" + controller_.climb_mode.phase;
  if (mode_ == "dock") return dock_->phase();
  if (mode_ == "spin_search") return "spin_search:visual";
  if (mode_ != "approach") return {};
  if (!visual_enabled_) return "approach:navigation";
  if (tag_enabled_ && tag_.handedOff()) return std::string("approach:tag:") + tagStateName(tag_.state());
  return waiting_ ? "approach:waiting" : "approach:visual";
}

void Mission::pause() {
  if (mode_ == "climb") controller_.holdClimb();
}

void Mission::resume(double duration) {
  started_ += duration;
  if (mode_ == "climb") controller_.resumeClimb();
  else if (mode_ == "dock") dock_->resetInputs();
  else if (visual_enabled_) {
    const auto now = node_.now().seconds();
    visual_.resume(now);
    if (mode_ == "approach" && tag_enabled_) tag_.resume(now);
    waiting_ = 0.;
  }
}

void Mission::stop() {
  if (mode_ == "climb") {
    controller_.holdClimb();
    controller_.climb_prep_active = false;
    route_.reset();
  }
  if (mode_ == "dock") dock_->stop();
  mode_.clear();
}
}  // namespace bt
