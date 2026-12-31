#include "grasp_hexapod_bt_control/mission.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>

namespace bt {
namespace {
bool mapFrame(const std::string& frame) { return frame == "pv_map" || frame == "/pv_map"; }

bool rotation(const geometry_msgs::msg::Quaternion& q, Eigen::Matrix3d& output) {
  Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
  if (!std::isfinite(quat.norm()) || std::abs(quat.norm() - 1.) > .01) return false;
  output = quat.normalized().toRotationMatrix();
  return true;
}
}  // namespace

Navigation::Navigation(rclcpp::Node& node, const Topics& topics) {
  require_monitor_ = node.declare_parameter("require_climb_monitor", false);
  pose_age_ = node.declare_parameter("max_pose_age", .5);
  skew_ = node.declare_parameter("max_pose_skew", .2);
  boundary_age_ = node.declare_parameter("max_boundary_age", 1.);
  imu_age_ = node.declare_parameter("real_climb_max_imu_age", .2);
  for (auto limit : {pose_age_, skew_, boundary_age_, imu_age_})
    if (!std::isfinite(limit) || limit <= 0.) throw std::invalid_argument("invalid navigation timeout");

  auto qos = rclcpp::SensorDataQoS().keep_last(1);
  using Pose = geometry_msgs::msg::PoseStamped;
  using Boundary = geometry_msgs::msg::PolygonStamped;
  using Imu = sensor_msgs::msg::Imu;
  using Bool = std_msgs::msg::Bool;
  for (const bool base : {true, false}) {
    subscriptions_.push_back(node.create_subscription<Pose>(
        topics.get("shared", base ? "base_pose" : "xiaolan_pose"), qos,
        [this, base, &node](Pose::ConstSharedPtr msg) {
          auto& received = base ? base_received_ : xiaolan_received_;
          received = 0.;
          auto& stamp = base ? base_ : xiaolan_;
          double t = seconds(msg->header.stamp);
          if (!mapFrame(msg->header.frame_id) || t <= stamp || !recent(t, node.now().seconds(), pose_age_)) return;
          const auto& p = msg->pose.position;
          Eigen::Vector3d position(p.x, p.y, p.z);
          Eigen::Matrix3d r;
          if (!position.allFinite() || !rotation(msg->pose.orientation, r)) return;
          auto& transform = base ? state_.pv_from_base : state_.pv_from_xiaolan;
          transform.setIdentity();
          transform.block<3, 3>(0, 0) = r;
          transform.block<3, 1>(0, 3) = position;
          stamp = t;
          received = steadyNow();
        }));
  }
  subscriptions_.push_back(node.create_subscription<Boundary>(
      topics.get("shared", "pv_boundary"), qos, [this, &node](Boundary::ConstSharedPtr msg) {
        boundary_received_ = 0.;
        const double t = seconds(msg->header.stamp);
        const auto& points = msg->polygon.points;
        if (!mapFrame(msg->header.frame_id) || t <= boundary_ || !recent(t, node.now().seconds(), boundary_age_)
            || points.size() < 3 || points.size() > 4096) return;
        std::vector<Eigen::Vector2d> polygon;
        double twice_area = 0.;
        for (size_t i = 0; i < points.size(); ++i) {
          const auto& p = points[i];
          const auto& next = points[(i + 1) % points.size()];
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
          polygon.emplace_back(p.x, p.y);
          twice_area += p.x * next.y - p.y * next.x;
        }
        if (!std::isfinite(twice_area) || std::abs(twice_area) < 1e-6) return;
        state_.pv_boundary = std::move(polygon);
        boundary_ = t;
        boundary_received_ = steadyNow();
      }));
  subscriptions_.push_back(node.create_subscription<Bool>(
      topics.get("shared", "landing_confirmed"), qos,
      [this](Bool::ConstSharedPtr msg) { landing_received_ = msg->data ? steadyNow() : 0.; }));
  subscriptions_.push_back(node.create_subscription<Imu>(
      topics.get("shared", "imu"), qos, [this, &node](Imu::ConstSharedPtr msg) {
        const double t = seconds(msg->header.stamp);
        imu_received_ = 0.;
        const auto& v = msg->angular_velocity;
        const double speed = Eigen::Vector3d(v.x, v.y, v.z).norm();
        if (t <= imu_stamp_ || !recent(t, node.now().seconds(), imu_age_) || !std::isfinite(speed)
            || !std::isfinite(msg->orientation_covariance[0])
            || !std::isfinite(msg->angular_velocity_covariance[0])
            || msg->orientation_covariance[0] < 0 || msg->angular_velocity_covariance[0] < 0
            || !rotation(msg->orientation, rotation_)) return;
        angular_speed_ = speed;
        imu_stamp_ = t;
        imu_received_ = steadyNow();
      }));
}

void Navigation::configure(Controller& c, double speed, double yaw) {
  const auto compact = c.climb_mode.loadConfig();
  core::validateClimbCompact(compact);
  const auto model = ament_index_cpp::get_package_share_directory("grasp_hexapod_description");
  const auto geometry = core::deriveCompactApproachGeometry(
      compact, model + "/meshes/xiaolan/base_link_xiaolan.STL");
  for (const std::string side : {"left", "right"})
    c.approach_mode.configureFixedApproach(geometry.targets.at(side), side, .03, speed, yaw,
                                         geometry.xiaolan_keepout_polygon_xy_m, .13);
}

core::NavigationState Navigation::snapshot(double now, bool boundary) const {
  auto value = state_;
  const auto t = steadyNow();
  value.landing_confirmed = recent(landing_received_, t, .3);
  value.stamp = std::min(base_, xiaolan_);
  value.valid = recent(base_, now, pose_age_) && recent(xiaolan_, now, pose_age_) &&
      recent(base_received_, t, pose_age_) && recent(xiaolan_received_, t, pose_age_) &&
      std::abs(base_ - xiaolan_) <= skew_ &&
      (!boundary || (recent(boundary_, now, boundary_age_) && recent(boundary_received_, t, boundary_age_)));
  return value;
}

void Navigation::requireMonitorInputs(double now) const {
  if (!require_monitor_) return;
  if (!snapshot(now, false).valid || !imuValid(now) ||
      std::max({base_, xiaolan_, imu_stamp_}) - std::min({base_, xiaolan_, imu_stamp_}) > skew_)
    throw std::runtime_error("climb monitor requires fresh synchronized RTK/IMU");
}

void Navigation::startMonitor(double now, const Controller& c) {
  requireMonitorInputs(now);
  auto poses = snapshot(now, false);
  errors_ = 0;
  monitoring_ = poses.valid && imuValid(now);
  if (!monitoring_) return;
  start_pose_ = poses.pv_from_base;
  start_rotation_ = rotation_;
  start_plan_ = core::worldFromBase(c.climb_mode.base_pose.value());
}

void Navigation::monitor(double now, const Controller& c) {
  if (!monitoring_) return;
  auto poses = snapshot(now, false);
  if (!poses.valid || !imuValid(now) || !c.climb_mode.base_pose)
    throw std::runtime_error("climb monitor lost RTK/IMU or plan");
  const Eigen::Matrix4d relative = start_pose_.inverse() * poses.pv_from_base;
  const Eigen::Matrix4d plan = start_plan_.inverse() * core::worldFromBase(*c.climb_mode.base_pose);
  const double distance = (relative.block<3, 1>(0, 3) - plan.block<3, 1>(0, 3)).norm();
  const double angle = core::rotationAngle(plan.block<3, 3>(0, 0).transpose() * start_rotation_.transpose() * rotation_);
  if (distance <= .05 && angle <= 10. * M_PI / 180. && angular_speed_ <= 30. * M_PI / 180.) {
    errors_ = 0;
  } else if (++errors_ >= 3) {
    throw std::runtime_error("climb RTK position, IMU attitude or angular speed exceeds tracking limits");
  }
}
}  // namespace bt
