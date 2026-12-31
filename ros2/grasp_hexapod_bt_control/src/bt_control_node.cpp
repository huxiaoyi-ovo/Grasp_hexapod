#include "grasp_hexapod_bt_control/safety.hpp"
#include "grasp_hexapod_bt_control/topics.hpp"
#include "grasp_hexapod_bt_control/mission.hpp"

#include <cctype>
#include <optional>
#include <grasp_hexapod_msgs/msg/mode_status.hpp>
#include <grasp_hexapod_msgs/srv/gripper_act.hpp>
#include <grasp_hexapod_msgs/srv/switch_mode.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

namespace bt {
using Switch = grasp_hexapod_msgs::srv::SwitchMode;
using Grip = grasp_hexapod_msgs::srv::GripperAct;
using Status = grasp_hexapod_msgs::msg::ModeStatus;
using Hold = std_msgs::msg::String;
using Desired = std_msgs::msg::Float64MultiArray;
using Header = std::shared_ptr<rmw_request_id_t>;


static core::ControlPaths paths() {
  const auto config = ament_index_cpp::get_package_share_directory("grasp_hexapod_control") + "/config/";
  return {config + "climb_compact.json", config + "workspace_bounds.csv"};
}

// All callbacks use one mutually exclusive group. A service call stores only
// its request header. The executor stays available for feedback and cancellation.
class Scheduler : public rclcpp::Node {
 public:
  Scheduler() : Node("bt_control_node", "/hexapod_sim"), topics_(*this),
      controller_(1. / 30., declare_parameter("enable_link_collision_check", false), false, paths()) {
    frame_.max_age = positive("max_feedback_age", .30);
    frame_.max_skew = positive("max_feedback_skew", .20);
    lease_ = positive("bt_hold_lease_s", .15);
    cmd_age_ = positive("max_cmd_vel_age", .20);
    max_speed_ = positive("max_linear_speed", .20);
    max_yaw_ = positive("max_yaw_rate", .955);
    grip_timeout_ = positive("gripper_timeout_s", 5.);
    if (frame_.max_skew > frame_.max_age || lease_ <= controller_.dt)
      throw std::invalid_argument("invalid feedback skew or hold lease");
    configureWalk();
    const auto inputs = topics_.legs("joint_feedback"), outputs = topics_.legs("joint_command");
    for (int i = 0; i < 6; ++i) {
      joint_pub_[i] = create_publisher<Desired>(outputs[i], 1);
      feedback_[i] = create_subscription<Feedback>(inputs[i], 1, [this, i](Feedback::ConstSharedPtr msg) {
        if (!frame_.accept(i, *msg, now().nanoseconds(), steadyNow()))
          feedbackFault("invalid or out-of-order feedback: " + std::string(core::kLegNames[i]));
        else if (frame_.fresh.all())
          dispatch(false);
      });
    }
    velocity_ = create_subscription<Twist>(topics_.get("walk", "cmd_vel"), 1,
        [this](Twist::ConstSharedPtr msg, const rclcpp::MessageInfo& info) {
          const auto source = info.get_rmw_message_info().source_timestamp;
          const double age = source > 0 ? (system_clock_.now().nanoseconds() - source) * 1e-9 : 0.;
          if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
              !std::isfinite(msg->angular.z) || age < -.05 || age > cmd_age_) {
            cmd_stamp_ = 0;
            return;
          }
          cmd_ = command(*msg, max_speed_, max_yaw_);
          cmd_stamp_ = steadyNow() - std::max(age, 0.);
        });
    status_pub_ = create_publisher<Status>(topics_.get("bt", "mode_status"), 10);
    hold_ = create_subscription<Hold>(topics_.get("bt", "hold_motion"), 32,
        [this](Hold::ConstSharedPtr msg) {
          const auto& command = msg->data;
          if (command.rfind("ABORT", 0) == 0) {
            latched_ = false;
            target_.reset();  // Also clear the hold target between actions.
            if (active()) finish("failed", command);
            else if (ready_) {
              ready_ = false;
              status("failed", command);
            }
            return;
          }
          if (command == "RESUME") {
            latched_ = false;
            hold_until_ = 0.;
            return;
          }
          // An explicit PAUSE survives loss of the BT node and can arrive
          // before the independent service request. Legacy holds expire.
          if (command == "PAUSE") latched_ = true;
          if (!active()) return;
          hold_until_ = steadyNow() + lease_;
          pause();
        });
    grip_ = create_client<Grip>(topics_.get("services", "gripper_act"));
    mission_ = std::make_unique<Mission>(*this, topics_, controller_);
    service_ = create_service<Switch>(topics_.get("services", "switch_mode"),
        [this](Header header, Switch::Request::SharedPtr req) { request(header, req->target_mode); });
    {
      Endpoints verify(get_namespace(), get_parameter("enable_sim_climb").as_bool() ||
                                        get_parameter("enable_sim_dock").as_bool());
      for (const auto& pub : joint_pub_) verify(pub->get_topic_name());
      for (const auto& sub : feedback_) verify(sub->get_topic_name());
      verify(velocity_->get_topic_name());
      verify(hold_->get_topic_name());
      verify(status_pub_->get_topic_name());
      verify(grip_->get_service_name());
      verify(service_->get_service_name());
      // Mission creates these endpoints conditionally. Resolve the same
      // relative names through rclcpp, including ROS topic-only remaps.
      const auto topics = get_node_topics_interface();
      std::set<std::string> inputs;
      auto check = [&](const char* section, const char* key) {
        // Search and approach intentionally subscribe to the same vision inputs.
        const auto input = topics_.get(section, key);
        if (inputs.insert(input).second) verify(topics->resolve_topic_name(input));
      };
      for (auto key : {"imu", "base_pose", "xiaolan_pose", "pv_boundary", "landing_confirmed"})
        check("shared", key);
      for (auto section : {"spin_search", "approach"}) {
        check(section, "target");
        check(section, "perception_status");
      }
      check("approach", "tag_detections");
      for (auto key : {"lock_confirmed", "dock_image_topic", "dock_camera_info_topic"})
        check("dock", key);
      verify(topics->resolve_topic_name("grasp_hexapod/sim/climb_reference"));
    }
    status("idle", "call home first");
    // Watchdogs keep their original wall cadence even with no feedback.
    watchdog_ = create_wall_timer(std::chrono::duration<double>(controller_.dt),
                                  [this]() { dispatch(true); });
    // A frame completed just before the grid must not wait for another leg.
    timer_ = create_wall_timer(std::chrono::milliseconds(1), [this]() { dispatch(false); });
  }

 private:
  enum class Stage { Hold, Start, Open, Reset, Verify, Run };

  void dispatch(bool watchdog) {
    if (!watchdog && !frame_.fresh.all()) return;
    const double t = steadyNow();
    if (!watchdog && !cadence_.due(t)) return;
    try {
      tick(t);
    } catch (const std::exception& error) {
      feedbackFault(std::string("control error: ") + error.what());
    }
  }

  void configureWalk() {
    // The core copies these values at startup. Never advertise hot changes.
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    auto number = [&](const std::string& name, double fallback) {
      const double value = declare_parameter(name, fallback, descriptor);
      if (!std::isfinite(value)) throw std::invalid_argument(name + " must be finite");
      return value;
    };
    auto frames = [&](const std::string& name, int fallback, int low, int high) {
      const auto value = declare_parameter<int64_t>(name, fallback, descriptor);
      if (value < low || value > high) throw std::invalid_argument(name + " out of range");
      return static_cast<int>(value);
    };

    auto& guard = controller_.walk_guard;
    guard.enabled = declare_parameter("walk_tracking_guard", true, descriptor);
    guard.rate_limit = number("walk_guard_rate_limit", guard.rate_limit);
    guard.envelope = number("walk_guard_envelope", guard.envelope);
    guard.lag_frames = frames("walk_guard_lag_frames", guard.lag_frames, 1, 10);
    guard.fault_error = number("walk_guard_fault_error", guard.fault_error);
    guard.fault_frames = frames("walk_guard_fault_frames", guard.fault_frames, 1, 30);
    guard.stall_window_frames = frames("walk_guard_stall_window_frames", guard.stall_window_frames, 5, 90);
    guard.stall_max_lag_frames = frames("walk_guard_stall_max_lag_frames", guard.stall_max_lag_frames,
                                        0, guard.stall_window_frames - 5);
    guard.stall_min_motion = number("walk_guard_stall_min_motion", guard.stall_min_motion);
    guard.stall_ratio = number("walk_guard_stall_ratio", guard.stall_ratio);
    if (!(guard.rate_limit > 0. && guard.rate_limit <= 8.) ||
        !(guard.envelope >= 4. * controller_.dt && guard.envelope <= 1.) ||
        !(guard.fault_error > 0. && guard.fault_error < guard.envelope) ||
        !(guard.stall_min_motion > .05 && guard.stall_min_motion <= 1.) ||
        !(guard.stall_ratio > 0. && guard.stall_ratio < 1.))
      throw std::invalid_argument("walk_guard_* parameters out of range");

    auto& approach = controller_.approach_mode;
    auto& comp = approach.knee_sag_comp;
    comp.enabled = declare_parameter("walk_knee_sag_comp", comp.enabled, descriptor);
    comp.ref_deg = number("walk_knee_sag_ref_deg", comp.ref_deg);
    comp.gain = number("walk_knee_sag_gain", comp.gain);
    if (comp.ref_deg < 0. || comp.ref_deg > 6. || comp.gain < 0. || comp.gain > 1.)
      throw std::invalid_argument("walk_knee_sag_* parameters out of range");
    const double phase = number("walk_phase_duration", .40);
    const double transfer = number("walk_transfer_duration", controller_.dt);
    if (!approach.setGaitTiming(phase, transfer))
      throw std::invalid_argument("invalid walk_phase_duration or walk_transfer_duration");
  }

  double positive(const std::string& name, double value) {
    value = declare_parameter(name, value);
    if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(name + " must be positive");
    return value;
  }
  bool active() const { return !waiters_.empty(); }

  void status(const std::string& state, const std::string& message = {}) {
    status_.header.stamp = now();
    status_.status = state;
    status_.message = message;
    status_pub_->publish(status_);
    heartbeat_ = steadyNow() + 1.;
  }

  void reply(const Header& header, bool success, const std::string& message) {
    Switch::Response result;
    result.success = success;
    result.message = message;
    try {
      service_->send_response(*header, result);
    } catch (const rclcpp::exceptions::RCLError& error) {
      RCLCPP_WARN(get_logger(), "Mode client disconnected: %s", error.what());
    }
  }

  void pause() {
    if (status_.status == "paused") return;
    pause_start_ = steadyNow();
    if (stage_ == Stage::Run) mission_->pause();
    status("paused", latched_ ? "bt PAUSE" : "bt hold lease");
  }

  void finish(const std::string& state, std::string reason) {
    if (!active()) return;
    if (grip_id_) grip_->remove_pending_request(*grip_id_);
    grip_id_.reset();
    grip_result_.reset();
    if ((stage_ == Stage::Reset || stage_ == Stage::Verify) && state != "success") ready_ = false;
    if (state != "success") {
      target_.reset();
      if (status_.mode == "climb" || status_.mode == "dock" ||
          status_.mode == "release" || status_.mode == "home") ready_ = false;
    }
    mission_->stop();
    controller_.reset_active = false;
    controller_.clearWalkGuardHistory();
    stage_ = Stage::Hold;
    hold_until_ = 0.;
    status(state, reason);
    for (auto& header : waiters_) reply(header, state == "success", reason);
    waiters_.clear();
  }

  void feedbackFault(const std::string& reason) {
    // On loss of the frame, never replay a pre-fault target after reconnection.
    frame_.fresh.reset();  // Keep accepted stamps as the high-water marks.
    const bool was_enabled = ready_ || target_.has_value();
    ready_ = false;
    target_.reset();
    if (active()) finish("failed", reason);
    else if (was_enabled) status("failed", reason + ": call home first");
  }

  void request(const Header& header, std::string mode) {
    for (auto& c : mode) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (mode != "home" && mode != "walk" && mode != "release" && mode != "climb" &&
        mode != "dock" && mode != "approach" && mode != "spin_search")
      return reply(header, false, "unknown mode: " + mode);
    const auto rejected = mission_->reject(mode);
    if (!rejected.empty()) return reply(header, false, rejected);
    if (active() && mode == status_.mode) {
      if (waiters_.size() >= 8) return reply(header, false, "too many mode waiters");
      waiters_.push_back(header);
      return;
    }
    if (active() && (status_.mode == "climb" || status_.mode == "dock") && mode != "home")
      return reply(header, false, "interrupt climb/dock with home or ABORT first");
    if (active() && status_.mode == "release" && mode != "home")
      return reply(header, false, "interrupt release with home or ABORT first");
    if (!ready_ && mode != "home") return reply(header, false, "call home first");
    const bool preempt_motion = active() && (stage_ == Stage::Run || stage_ == Stage::Reset || stage_ == Stage::Verify);
    if (active()) finish("preempted", "preempted by " + mode);
    waiters_.push_back(header);
    ++status_.run;
    status_.mode = mode;
    status("running");
    stage_ = Stage::Start;
    reset_first_ = preempt_motion && mode != "home";
    if (mode == "home") ready_ = false;
    started_ = steadyNow();
    if (latched_) pause();
  }

  void beginGrip(double t) {
    stage_ = Stage::Open;
    status("running", status_.mode == "dock" ? "dock:clamp" : "gripper:open");
    deadline_ = t + grip_timeout_;
    grip_result_.reset();
  }

  void openStep(double t) {
    if (!grip_result_ && !grip_id_ && grip_->service_is_ready()) {
      auto request = std::make_shared<Grip::Request>();
      request->action = status_.mode == "dock" ? "clamp" : "open";
      const auto run = status_.run;
      auto pending = grip_->async_send_request(request, [this, run](rclcpp::Client<Grip>::SharedFuture f) {
        if (!active() || status_.run != run || stage_ != Stage::Open || !grip_id_) return;
        grip_id_.reset();
        auto response = f.get();
        if ((status_.status == "paused" ? pause_start_ : steadyNow()) >= deadline_) grip_result_ = std::make_pair(false, "gripper timeout");
        else grip_result_ = std::make_pair(response->success, response->message);
      });
      grip_id_ = pending.request_id;
    }
    if (!grip_result_) return;
    if (status_.mode == "home") beginReset(t);  // Reset even if open failed. Report both at the end.
    else finish(grip_result_->first ? "success" : "failed", grip_result_->second);
  }

  void beginReset(double t) {
    ready_ = false;
    controller_.resetToStand(frame_.q);
    stage_ = Stage::Reset;
    status("running", "reset");
    deadline_ = t + controller_.reset_duration + 3.;
  }

  void start(double t) {
    if (reset_first_) {
      reset_first_ = false;
      beginReset(t);
    } else if (status_.mode == "home" || status_.mode == "release") {
      beginGrip(t);
    } else if (status_.mode != "walk") {
      mission_->start(status_.mode, frame_.q);
      stage_ = Stage::Run;
      status("running", mission_->phase());
    } else {
      controller_.mission.cancel("BT walk");
      controller_.abortClimb();
      controller_.exitDock(frame_.q);
      controller_.setMode(Controller::kApproach);
      controller_.approach_mode.cancelAutonomousApproach("BT walk");
      stage_ = Stage::Run;
    }
  }

  void publish(const JointAngles& target) {
    for (int leg = 0; leg < 6; ++leg) {
      if (!withinLimits(leg, target[leg])) throw std::runtime_error("invalid controller target");
    }
    Desired msg;
    msg.data.resize(10);
    msg.data[0] = 1.;
    for (int leg = 0; leg < 6; ++leg) {
      for (int j = 0; j < 3; ++j) msg.data[1 + j] = target[leg][j];
      joint_pub_[leg]->publish(msg);
    }
  }

  void advance(double t) {
    if (stage_ == Stage::Start) start(t);
    if (stage_ == Stage::Open) openStep(t);
    if (stage_ == Stage::Reset) {
      target_ = controller_.update(frame_.q, Eigen::Vector4d::Zero());
      if (!controller_.reset_active) stage_ = Stage::Verify;
    } else if (stage_ == Stage::Verify) {
      // Only a new feedback frame can confirm the final reset target.
      for (int leg = 0; leg < 6; ++leg)
        if ((frame_.q[leg] - controller_.q_init[leg]).cwiseAbs().maxCoeff() > .08) return;
      ready_ = status_.mode != "home" || grip_result_->first;
      if (status_.mode == "home") finish(ready_ ? "success" : "failed", grip_result_->second);
      else stage_ = Stage::Start;
    } else if (stage_ == Stage::Run) {
      Result result;
      if (status_.mode == "walk") target_ = controller_.update(frame_.q, cmd_);
      else {
        JointAngles next = frame_.q;
        result = mission_->step(frame_.q, next);
        target_ = next;
        const auto phase = mission_->phase();
        if (phase != status_.message) status("running", phase);
      }
      if (controller_.walk_guard_fault) {
        ready_ = false;
        finish("failed", "joint tracking error: call home first");
      } else if (result) {
        if (result->first && status_.mode == "dock") beginGrip(t);
        else finish(result->first ? "success" : "failed", result->second);
      }
    }
  }

  void tick(double t) {
    if (t >= heartbeat_) status(status_.status, status_.message);
    if (!frame_.healthy(now().nanoseconds(), t)) {
      if (target_ || ready_ || (active() && t - started_ > frame_.max_age))
        feedbackFault("joint feedback missing, stale or skewed");
      else if (frame_.fresh.all())
        frame_.fresh.reset();
      return;
    }
    const bool resetting = stage_ == Stage::Reset || stage_ == Stage::Verify;
    if (active() && status_.status == "paused") {
      if (latched_ || t < hold_until_) {
        if (cadence_.take(t, frame_) && target_) publish(*target_);
        return;
      }
      if (resetting || stage_ == Stage::Open) deadline_ += t - pause_start_;
      if (stage_ == Stage::Run) mission_->resume(t - pause_start_);
      controller_.clearWalkGuardHistory();
      status("running");
    }
    if (active() && status_.mode == "walk" && t - cmd_stamp_ > cmd_age_)
      finish("failed", "cmd_vel lost");
    if (resetting && status_.status != "paused" && t >= deadline_) {
      ready_ = false;
      finish("failed", "home reset timeout");
    }
    if (stage_ == Stage::Open && !grip_result_ && t >= deadline_) {
      if (grip_id_) grip_->remove_pending_request(*grip_id_);
      grip_id_.reset();
      grip_result_ = std::make_pair(false, "gripper timeout");
      // Home still resets on the next complete frame and reports both results.
      if (status_.mode != "home") finish("failed", grip_result_->second);
    }
    if (!cadence_.take(t, frame_)) return;
    if (active()) advance(t);
    if (target_) publish(*target_);
  }

  Topics topics_;
  Controller controller_;
  ControlCadence cadence_{controller_.dt};
  std::unique_ptr<Mission> mission_;
  Frame frame_;
  std::optional<JointAngles> target_;
  bool ready_ = false, reset_first_ = false, latched_ = false;
  Stage stage_ = Stage::Hold;
  double lease_, cmd_age_, max_speed_, max_yaw_, grip_timeout_;
  double pause_start_ = 0., started_ = 0., deadline_ = 0., hold_until_ = 0., cmd_stamp_ = 0., heartbeat_ = 0.;
  Eigen::Vector4d cmd_ = Eigen::Vector4d::Zero();
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  Status status_;
  std::vector<Header> waiters_;
  std::optional<int64_t> grip_id_;
  std::optional<std::pair<bool, std::string>> grip_result_;
  rclcpp::Client<Grip>::SharedPtr grip_;
  rclcpp::Service<Switch>::SharedPtr service_;
  std::array<rclcpp::Subscription<Feedback>::SharedPtr, 6> feedback_;
  std::array<rclcpp::Publisher<Desired>::SharedPtr, 6> joint_pub_;
  rclcpp::Publisher<Status>::SharedPtr status_pub_;
  rclcpp::Subscription<Hold>::SharedPtr hold_;
  rclcpp::Subscription<Twist>::SharedPtr velocity_;
  rclcpp::TimerBase::SharedPtr timer_, watchdog_;
};
}  // namespace bt

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<bt::Scheduler>());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("bt_control_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
