#pragma once

#include "grasp_hexapod_bt_control/safety.hpp"
#include "grasp_hexapod_bt_control/topics.hpp"
#include "grasp_hexapod_bt_control/visual_guidance.h"
#include "grasp_hexapod_bt_control/tag_guidance.h"
#include "grasp_hexapod_control_cpp/ring_controller.h"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>
#include <optional>

namespace bt {
namespace guidance = grasp_hexapod_bt_control;
namespace ring = grasp_hexapod_ring;
using Controller = ring::RingController;
using Result = std::optional<std::pair<bool, std::string>>;

inline double seconds(const builtin_interfaces::msg::Time& stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return 0.;
  return stamp.sec + stamp.nanosec * 1e-9;
}

inline bool recent(double stamp, double now, double age) {
  return stamp > 0. && now >= stamp && now - stamp <= age;
}

class Navigation {
 public:
  Navigation(rclcpp::Node& node, const Topics& topics);
  void configure(Controller& controller, double speed, double yaw);
  core::NavigationState snapshot(double now, bool boundary = true) const;
  bool imuValid(double now) const {
    return recent(imu_stamp_, now, imu_age_) && recent(imu_received_, steadyNow(), imu_age_);
  }
  double yaw() const { return std::atan2(rotation_(1, 0), rotation_(0, 0)); }
  void requireMonitorInputs(double now) const;
  void startMonitor(double now, const Controller& controller);
  void monitor(double now, const Controller& controller);

 private:
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  core::NavigationState state_;
  Eigen::Matrix3d rotation_ = Eigen::Matrix3d::Identity(), start_rotation_;
  Eigen::Matrix4d start_pose_, start_plan_;
  double base_ = 0., xiaolan_ = 0., boundary_ = 0., imu_stamp_ = 0., angular_speed_ = 0.;
  double pose_age_, skew_, boundary_age_, imu_age_;
  // An invalid packet clears receipt validity, never the last accepted measurement stamp.
  double landing_received_ = 0., base_received_ = 0., xiaolan_received_ = 0.;
  double boundary_received_ = 0., imu_received_ = 0.;
  bool monitoring_ = false, require_monitor_ = false;
  int errors_ = 0;
};

class Dock {
 public:
  Dock(rclcpp::Node& node, const Topics& topics, Controller& controller);
  ~Dock();
  void start(const JointAngles& q);
  Result step(const JointAngles& q, JointAngles& target);
  void resetInputs();
  std::string phase() const;
  void stop();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// The scheduler owns the service, the complete-frame gate and the only command
// publishers. Mission modes produce candidate angles and an optional outcome.
class Mission {
 public:
  Mission(rclcpp::Node& node, const Topics& topics, Controller& controller);
  std::string reject(const std::string& mode) const;
  void start(const std::string& mode, const JointAngles& q);
  Result step(const JointAngles& q, JointAngles& target);
  void pause();
  void resume(double duration);
  std::string phase() const;
  void stop();

 private:
  void subscribeVisual(const Topics& topics);
  Result visualStep(const JointAngles& q, JointAngles& target);
  Result climbStep(const JointAngles& q, JointAngles& target);
  void enterClimb(const JointAngles& q);
  void publishReference();
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr reference_;
  Eigen::Matrix4d start_plan_;

  rclcpp::Node& node_;
  Controller& controller_;
  Navigation navigation_;
  guidance::VisualGuidance visual_;
  guidance::TagGuidance tag_;
  std::unique_ptr<Dock> dock_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> vision_;
  std::optional<core::ClimbCompactConfig> climb_template_, route_;
  bool enable_climb_, visual_enabled_, tag_enabled_, arbitration_, prep_ = false;
  std::string mode_, failure_;
  double wait_timeout_, approach_timeout_, climb_timeout_, dock_timeout_;
  double started_ = 0., waiting_ = 0., draining_ = 0.;
};
}  // namespace bt
