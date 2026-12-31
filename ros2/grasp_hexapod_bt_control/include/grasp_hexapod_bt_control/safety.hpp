#pragma once

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "grasp_hexapod_control_cpp/types.h"

namespace bt {
namespace core = grasp_hexapod_control_cpp;
using core::JointAngles;
using Twist = geometry_msgs::msg::Twist;
using Feedback = sensor_msgs::msg::JointState;

inline Eigen::Vector4d command(const Twist& input, double speed, double yaw) {
  Eigen::Vector2d xy(input.linear.y, input.linear.x);  // right, forward
  if (!xy.allFinite() || !std::isfinite(input.angular.z)) return Eigen::Vector4d::Zero();
  if (xy.norm() > speed) xy *= speed / xy.norm();
  return {xy.x(), xy.y(), 0., std::clamp(input.angular.z, -yaw, yaw)};
}

inline bool withinLimits(int leg, const Eigen::Vector3d& q, double margin = 0.) {
  static const auto lower = core::jointLower();
  static const auto upper = core::jointUpper();
  return q.allFinite() && (q.array() >= lower[leg].array() - margin).all() &&
         (q.array() <= upper[leg].array() + margin).all();
}

struct Frame {
  JointAngles q{};
  std::array<int64_t, 6> stamp{};
  std::bitset<6> fresh{};
  std::array<double, 6> received{};
  double max_age = .30, max_skew = .20;

  bool accept(int leg, const Feedback& msg, int64_t now_ns, double steady) {
    const auto stamp_ns = static_cast<int64_t>(msg.header.stamp.sec) * 1000000000LL +
                          msg.header.stamp.nanosec;
    if (stamp_ns <= stamp[leg] || stamp_ns > now_ns || (now_ns - stamp_ns) * 1e-9 > max_age ||
        msg.header.stamp.nanosec >= 1000000000U || msg.position.size() != 3 || msg.name.size() != 3)
      return false;
    Eigen::Vector3d angles;
    for (int j = 0; j < 3; ++j) {
      const auto name = std::string(core::kLegNames[leg]) + "_" + core::kJointNames[j] + "_joint";
      auto it = std::find(msg.name.begin(), msg.name.end(), name);
      if (it == msg.name.end()) return false;
      angles[j] = msg.position[it - msg.name.begin()];
    }
    // The LX-15D encoder can round a limit by half of one 0.24 degree step.
    if (!withinLimits(leg, angles, .0021)) return false;
    q[leg] = angles;
    stamp[leg] = stamp_ns;
    received[leg] = steady;
    fresh.set(leg);
    return true;
  }

  bool healthy(int64_t now_ns, double steady) const {
    const auto span = std::minmax_element(stamp.begin(), stamp.end());
    return *span.first > 0 && *span.second <= now_ns &&
        (now_ns - *span.first) * 1e-9 <= max_age &&
        (*span.second - *span.first) * 1e-9 <= max_skew &&
        steady - *std::min_element(received.begin(), received.end()) <= max_age;
  }

  bool take() {
    if (!fresh.all()) return false;
    fresh.reset();
    return true;
  }
};
// All times are steady seconds. Only a successful six-leg take moves the grid.
// A delayed wakeup may recover sub-millisecond jitter, never whole lost ticks.
class ControlCadence {
 public:
  explicit ControlCadence(double dt) : period_(dt) {}

  bool due(double now) const { return now >= next_; }

  bool take(double now, Frame& frame) {
    if (!due(now) || !frame.take()) return false;
    next_ = (now - next_ < .001 ? next_ : now) + period_;
    return true;
  }

 private:
  const double period_;
  double next_ = -1.;
};
}  // namespace bt
