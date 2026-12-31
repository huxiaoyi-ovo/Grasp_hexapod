#include "grasp_hexapod_bt_control/mission.hpp"
#include "grasp_hexapod_control_cpp/config_io.h"
#include "grasp_hexapod_control_cpp/ring_detection.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <future>

namespace bt {
namespace {
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Lock = std_msgs::msg::Bool;
using Observation = ring::PerceptionResult;

cv::Mat grayscale(const Image& image) {
  int channels = 0;
  if (image.encoding == "mono8") channels = 1;
  if (image.encoding == "bgr8" || image.encoding == "rgb8") channels = 3;
  if (!channels || image.width == 0 || image.height == 0 || image.width > 4096 || image.height > 4096 ||
      image.step < image.width * channels || image.data.size() != size_t(image.step) * image.height)
    throw std::invalid_argument("invalid dock image layout");
  const cv::Mat view(image.height, image.width, channels == 1 ? CV_8UC1 : CV_8UC3,
                     const_cast<uint8_t*>(image.data.data()), image.step);
  if (channels == 1) return view;
  cv::Mat gray;
  cv::cvtColor(view, gray, image.encoding == "bgr8" ? cv::COLOR_BGR2GRAY : cv::COLOR_RGB2GRAY);
  return gray;
}

Observation observe(Image::ConstSharedPtr image, Info::ConstSharedPtr info,
                    Eigen::Matrix4d lock_from_camera, bool rectified) {
  Observation result;
  result.stamp = seconds(image->header.stamp);
  try {
    if (info->width != image->width || info->height != image->height ||
        info->header.frame_id != image->header.frame_id || image->header.frame_id.empty() ||
        std::abs(seconds(info->header.stamp) - result.stamp) > .2)
      throw std::invalid_argument("dock image and calibration mismatch");
    cv::Mat gray = grayscale(*image);
    cv::Mat raw_k(3, 3, CV_64F), rotation(3, 3, CV_64F), k(3, 3, CV_64F);
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
      k.at<double>(i, j) = info->p[4 * i + j];
      raw_k.at<double>(i, j) = info->k[3 * i + j];
      rotation.at<double>(i, j) = info->r[3 * i + j];
    }
    if (k.at<double>(0, 0) <= 0 || k.at<double>(1, 1) <= 0) k = raw_k.clone();
    const double fx = k.at<double>(0, 0), fy = k.at<double>(1, 1);
    if (!cv::checkRange(k) || fx <= 0 || fy <= 0 || std::abs(k.at<double>(2, 2) - 1.) > 1e-6)
      throw std::invalid_argument("invalid dock camera_info");
    if (!rectified) {
      cv::Mat distortion(info->d, true);
      if ((info->distortion_model != "plumb_bob" && info->distortion_model != "rational_polynomial") ||
          !cv::checkRange(raw_k) || !cv::checkRange(rotation) || std::abs(cv::determinant(rotation) - 1.) > 1e-4 ||
          raw_k.at<double>(0, 0) <= 0 || raw_k.at<double>(1, 1) <= 0 ||
          (!distortion.empty() && !cv::checkRange(distortion)))
        throw std::invalid_argument("unsupported raw dock camera calibration");
      cv::Mat x, y, output;
      cv::initUndistortRectifyMap(raw_k, distortion, rotation, k, gray.size(), CV_32FC1, x, y);
      cv::remap(gray, output, x, y, cv::INTER_LINEAR);
      gray = output;
    }
    const auto detection = ring::detectRings(gray);
    result.reason = detection.reason;
    if (detection.valid && detection.diameter > 0.) {
      const double z = fx * .182 / detection.diameter;
      Eigen::Matrix4d camera_pose = Eigen::Matrix4d::Identity();
      camera_pose(0, 3) = (detection.center.x - k.at<double>(0, 2)) * z / fx;
      camera_pose(1, 3) = (detection.center.y - k.at<double>(1, 2)) * z / fy;
      camera_pose(2, 3) = z;
      result.lock_from_pin = lock_from_camera * camera_pose;
      result.valid = result.lock_from_pin.allFinite();
    }
  } catch (const std::exception& error) {
    result.reason = error.what();
    result.valid = false;
  }
  return result;
}
}  // namespace

struct Dock::Impl {
  rclcpp::Node& node;
  Controller& controller;
  std::unique_ptr<ring::DockMode> state;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  Info::ConstSharedPtr info;
  Image::ConstSharedPtr image;
  std::future<Observation> pending;
  Observation observation;
  Eigen::Matrix4d transform;
  double max_age, lock_age;
  double floor = 0., last_image = 0., last_info = 0., locked = 0., aligned = 0.;
  bool rectified, active = false;

  Impl(rclcpp::Node& n, const Topics& topics, Controller& c) : node(n), controller(c) {
    const auto config = ament_index_cpp::get_package_share_directory("grasp_hexapod_control") +
                        "/config/dock_system.yaml";
    transform = core::loadDockSystem(config).lock_from_camera;
    rectified = node.declare_parameter("dock_image_is_rectified", false);
    max_age = node.declare_parameter("dock_max_perception_age", 1.);
    lock_age = node.declare_parameter("dock_lock_confirmation_max_age_s", .5);
    if (!std::isfinite(max_age) || !std::isfinite(lock_age) || max_age <= 0 || lock_age <= 0)
      throw std::invalid_argument("invalid dock freshness limits");
    auto qos = rclcpp::SensorDataQoS().keep_last(1);
    subscriptions.push_back(node.create_subscription<Info>(
        topics.get("dock", "dock_camera_info_topic"), qos, [this](Info::ConstSharedPtr m) {
          const auto t = seconds(m->header.stamp);
          if (!active || t <= last_info || !recent(t, node.now().seconds(), max_age)) return;
          last_info = t;
          info = m;
        }));
    subscriptions.push_back(node.create_subscription<Image>(
        topics.get("dock", "dock_image_topic"), qos, [this](Image::ConstSharedPtr m) {
          const auto t = seconds(m->header.stamp);
          if (!active || t <= last_image || !recent(t, node.now().seconds(), max_age)) return;
          last_image = t;
          image = m;
        }));
    subscriptions.push_back(node.create_subscription<Lock>(
        topics.get("dock", "lock_confirmed"), 1, [this](Lock::ConstSharedPtr m, const rclcpp::MessageInfo& meta) {
          const auto t = meta.get_rmw_message_info().source_timestamp * 1e-9;
          if (active && aligned > 0 && t > aligned && recent(t, rclcpp::Clock().now().seconds(), lock_age))
            locked = m->data ? steadyNow() : 0.;
        }));
    state = std::make_unique<ring::DockMode>(c.dt,
        [&c](const JointAngles& q, bool sync) { return sync ? c.syncActualFeet(q) : c.kinematic.forwardBase(q); },
        [this]() { return latest(); }, [this]() { reset(); },
        true, .05, 30., 10., .05, .5, .04, .003,
        [this](bool warning, const std::string& text) {
          if (warning) RCLCPP_WARN(node.get_logger(), "%s", text.c_str());
          else RCLCPP_INFO(node.get_logger(), "%s", text.c_str());
        }, .02);
    state->enableIncrementalDescent();
    c.attachDockMode(state.get());
  }

  void reset() {
    image.reset();
    info.reset();
    observation = {};
    floor = last_info = last_image = node.now().seconds();
    aligned = locked = 0.;
  }

  Observation latest() {
    // The ROS executor never waits for OpenCV. Limit to one in-flight detection
    // and one queued image. A reset fences off all previous captures.
    if (pending.valid() && pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      auto result = pending.get();
      if (result.stamp > floor) observation = result;
    }
    if (!pending.valid() && image && info && recent(last_image, node.now().seconds(), max_age))
      pending = std::async(std::launch::async, observe, std::move(image), info, transform, rectified);
    if (!recent(observation.stamp, node.now().seconds(), max_age)) {
      observation.valid = false;
      observation.reason = "missing or stale ring observation";
    }
    return observation;
  }
};

Dock::Dock(rclcpp::Node& n, const Topics& topics, Controller& c)
    : impl_(std::make_unique<Impl>(n, topics, c)) {}

Dock::~Dock() = default;
void Dock::resetInputs() { impl_->reset(); }
void Dock::start(const JointAngles& q) {
  impl_->reset();
  impl_->active = true;
  impl_->controller.enterDock(q);
}
void Dock::stop() {
  impl_->active = false;
  if (impl_->state->active) impl_->state->exit();
  impl_->reset();
}
std::string Dock::phase() const { return "dock:" + impl_->state->state; }

Result Dock::step(const JointAngles& q, JointAngles& target) {
  auto& d = *impl_;
  ring::DockRobotState robot;
  robot.joints = q;
  if (d.state->state == ring::DockMode::kAligned && recent(d.locked, steadyNow(), d.lock_age))
    robot.lock_confirmed = true;
  target = d.controller.update(q, Eigen::Vector4d::Zero(), nullptr, &robot);
  if (d.state->state == ring::DockMode::kAligned && !d.aligned) d.aligned = rclcpp::Clock().now().seconds();
  if (d.state->state == ring::DockMode::kFailed) return std::make_pair(false, d.state->reason);
  if (d.state->state == ring::DockMode::kSuccess) return std::make_pair(true, d.state->reason);
  return {};
}
}  // namespace bt
