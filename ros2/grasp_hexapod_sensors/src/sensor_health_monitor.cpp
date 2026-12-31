// Simulation-only counterpart of sensor_health_monitor.py.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <Eigen/Eigenvalues>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <grasp_hexapod_msgs/msg/sensor_health_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/bool.hpp>
#include <yaml-cpp/yaml.h>

namespace {
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using geometry_msgs::msg::PolygonStamped;
using geometry_msgs::msg::PoseStamped;
using grasp_hexapod_msgs::msg::SensorHealth;
using grasp_hexapod_msgs::msg::SensorHealthArray;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::JointState;
using sensor_msgs::msg::NavSatFix;
using std_msgs::msg::Bool;
constexpr double window = 2.;
constexpr char health_topic[] = "grasp_hexapod/sensor_health";

double steady_time() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

template<class T>
bool finite_xyz(const T &v) {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool unit(const geometry_msgs::msg::Quaternion &q) {
  return std::abs(std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w)) - 1.) <= .01;
}

template<class T>
bool all_finite(const T &values) {
  return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
}

bool covariance_ok(const std::array<double, 9> &v) {
  if (!(v[0] > 0. && v[4] > 0. && v[8] > 0.) || !all_finite(v)) return false;
  if (v[1] == 0. && v[2] == 0. && v[3] == 0. && v[5] == 0. && v[6] == 0. && v[7] == 0.)
    return true;
  if (std::abs(v[1] - v[3]) > 1e-12 || std::abs(v[2] - v[6]) > 1e-12 ||
      std::abs(v[5] - v[7]) > 1e-12) return false;
  // As with np.linalg.eigvalsh, use the lower triangle of the row-major message.
  Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> matrix(v.data());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(matrix, Eigen::EigenvaluesOnly);
  return solver.info() == Eigen::Success && solver.eigenvalues().minCoeff() >= 0.;
}

bool valid(const Imu &m, const std::string &) {
  return unit(m.orientation) && finite_xyz(m.angular_velocity) && finite_xyz(m.linear_acceleration)
      && covariance_ok(m.orientation_covariance);
}

bool valid(const NavSatFix &m, const std::string &) {
  return m.status.status >= 0 && m.status.status <= 2 && std::abs(m.latitude) <= 90.
      && std::abs(m.longitude) <= 180. && std::isfinite(m.altitude)
      && m.position_covariance_type >= 1 && m.position_covariance_type <= 3
      && covariance_ok(m.position_covariance);
}

bool valid(const JointState &m, const std::string &topic) {
  if (m.name.size() != 3 || m.position.size() != 3 || !all_finite(m.position)) return false;
  for (const auto suffix : {"thigh_joint", "knee_joint", "ankle_joint"}) {
    const auto expected = topic.substr(0, 3) + suffix;
    if (std::find(m.name.begin(), m.name.end(), expected) == m.name.end()) return false;
  }
  return true;
}

bool valid(const PoseStamped &m, const std::string &) {
  return m.header.frame_id == "pv_map" && unit(m.pose.orientation) && finite_xyz(m.pose.position);
}

bool valid(const PolygonStamped &m, const std::string &) {
  const auto &points = m.polygon.points;
  if (m.header.frame_id != "pv_map" || points.size() < 3 || points.size() > 4096) return false;
  double area = 0.;
  for (size_t i = 0; i < points.size(); ++i) {
    const auto &p = points[i];
    const auto &q = points[(i + 1) % points.size()];
    if (!finite_xyz(p)) return false;
    area += double(p.x) * q.y - double(p.y) * q.x;
  }
  return std::abs(area) > 1e-6;
}

bool valid(const CameraInfo &m, const std::string &) {
  return m.width && m.height && m.k[0] > 0. && m.k[4] > 0. && all_finite(m.k) && all_finite(m.d);
}

bool valid(const Image &m, const std::string &) {
  const unsigned channels = m.encoding == "mono8" ? 1 :
      (m.encoding == "rgb8" || m.encoding == "bgr8") ? 3 : 0;
  return m.width && m.width <= 4096 && m.height && m.height <= 4096 && channels
      && m.step >= m.width * channels && m.data.size() == uint64_t(m.height) * m.step;
}

bool valid(const Bool &m, const std::string &) { return m.data; }

struct Stream {
  std::string name;
  double max_age, min_freq;
  std::deque<double> arrivals;
  std::optional<double> received;
  int64_t stamp = 0;
  std::string error = "no frames";
  rclcpp::SubscriptionBase::SharedPtr subscription;

  Stream(const std::string &topic, const YAML::Node &config)
      : name(topic), max_age(config["max_age"].as<double>()),
        min_freq(config["min_freq"] ? config["min_freq"].as<double>() : 0.) {
    if (!std::isfinite(max_age) || max_age <= 0. || !std::isfinite(min_freq) || min_freq < 0.)
      throw std::invalid_argument("invalid max_age or min_freq for " + topic);
  }

  void trim(double steady) {
    while (!arrivals.empty() && steady - arrivals.front() > window) arrivals.pop_front();
  }

  template<class Message>
  void receive(const Message &msg, int64_t now_ns, double steady) {
    int64_t source = now_ns;  // Only the optional stereo heartbeat has no header.
    if constexpr (!std::is_same_v<Message, Bool>) {
      const auto &s = msg.header.stamp;
      source = s.sec < 0 || s.nanosec >= 1000000000 ? 0 : s.sec * 1000000000LL + s.nanosec;
    }
    received = steady;
    if (source <= stamp || source > now_ns) {
      error = "zero, reversed or future stamp";
      return;
    }
    stamp = source;
    if (!valid(msg, name)) {
      error = "invalid data";
      return;
    }
    error.clear();
    arrivals.push_back(steady);
    trim(steady);
  }

  void summarize(int64_t now_ns, double steady, double elapsed, SensorHealth &group,
                 DiagnosticStatus &diagnostic) {
    trim(steady);
    const double age = stamp ? std::max((now_ns - stamp) * 1e-9, steady - *received) : 999.;
    const double freq = arrivals.size() / std::clamp(elapsed, .001, window);
    std::string reason = error;
    if (reason.empty() && (stamp > now_ns || age > max_age)) reason = "stale or future stamp";
    if (reason.empty() && elapsed >= window && freq < min_freq) {
      std::ostringstream text;
      text << "rate " << std::fixed << std::setprecision(1) << freq << " Hz below "
           << std::defaultfloat << std::setprecision(6) << min_freq << " Hz";
      reason = text.str();
    }
    if (!reason.empty()) {
      if (!group.reason.empty()) group.reason += "; ";
      group.reason += name + " (" + reason + ")";
    }
    group.online = group.online && received.has_value();
    group.age_s = std::max(group.age_s, float(age));
    group.freq_hz = std::min(group.freq_hz, float(freq));
    auto &value = diagnostic.values.emplace_back();
    value.key = name;
    std::ostringstream text;
    text << std::fixed << std::setprecision(3) << age << " s, " << std::setprecision(1) << freq << " Hz";
    value.value = text.str();
  }
};

struct Group {
  std::string name;
  std::deque<Stream> streams;
};

class Monitor final : public rclcpp::Node {
 public:
  Monitor() : Node("sensor_health_monitor", "/hexapod_sim") {
    const std::string ns = get_namespace();
    if (ns != "/hexapod_sim" && ns.rfind("/hexapod_sim/", 0) != 0)
      throw std::invalid_argument("native monitor requires a /hexapod_sim namespace");
    check_topic(health_topic);
    check_topic("diagnostics");
    const auto share = ament_index_cpp::get_package_share_directory("grasp_hexapod_sensors");
    const auto config = YAML::LoadFile(declare_parameter("config", share + "/config/sensor_health.yaml"));
    if (!config.IsMap() || !config["sensors"].IsMap())
      throw std::invalid_argument("expected a sensors mapping");
    const auto sensors = config["sensors"];
    watch<Imu>(sensors, "imu", "grasp_hexapod/imu");
    watch<NavSatFix>(sensors, "gps", "fix");
    watch<PoseStamped>(sensors, "rtk", "grasp_hexapod/navigation/base_pose");
    watch<PoseStamped>(sensors, "rtk", "grasp_hexapod/navigation/xiaolan_pose");
    watch<PolygonStamped>(sensors, "rtk", "grasp_hexapod/navigation/pv_boundary");
    for (const auto leg : {"lb", "lf", "lm", "rb", "rf", "rm"})
      watch<JointState>(sensors, "servo", std::string(leg) + "_pos");
    watch<Image>(sensors, "mono", "dock_camera/image_raw");
    watch<CameraInfo>(sensors, "mono", "dock_camera/camera_info");
    const auto stereo = sensors["stereo"];
    if (stereo && !stereo.IsMap()) throw std::invalid_argument("expected a stereo mapping");
    if (stereo && stereo["enabled"] && stereo["enabled"].as<bool>())
      watch<Bool>(sensors, "stereo", "grasp_hexapod/stereo_ok");

    health_ = create_publisher<SensorHealthArray>(health_topic, 2);
    diagnostics_ = create_publisher<DiagnosticArray>("diagnostics", 2);
    const double hz = declare_parameter("publish_hz", 5.);
    if (!std::isfinite(hz) || hz <= 0. || 1e9 / hz < 1. ||
        1e9 / hz >= std::numeric_limits<int64_t>::max())
      throw std::invalid_argument("invalid publish_hz");
    started_ = steady_time();
    timer_ = create_wall_timer(std::chrono::nanoseconds(int64_t(1e9 / hz)), [this] { publish(); });
  }

 private:
  void check_topic(const std::string &topic) {
    if (get_node_topics_interface()->resolve_topic_name(topic) !=
        std::string(get_namespace()) + "/" + topic)
      throw std::invalid_argument("unexpected sensor topic remap: " + topic);
  }

  template<class Message>
  void watch(const YAML::Node &sensors, const std::string &name, const std::string &topic) {
    const auto group = sensors[name];
    if (!group || !group.IsMap() || (group["enabled"] && !group["enabled"].as<bool>()))
      throw std::invalid_argument("missing or disabled required sensor: " + name);
    const auto config = group[topic];
    if (!config || !config.IsMap() || (config["enabled"] && !config["enabled"].as<bool>()))
      throw std::invalid_argument("missing or disabled required stream: " + topic);
    check_topic(topic);
    if (groups_.empty() || groups_.back().name != name) groups_.push_back({name, {}});
    // Both deques keep references stable when new streams are added.
    auto &stream = groups_.back().streams.emplace_back(topic, config);
    stream.subscription = create_subscription<Message>(
        topic, rclcpp::SensorDataQoS(), [this, &stream](typename Message::ConstSharedPtr msg) {
          stream.receive(*msg, now().nanoseconds(), steady_time());
        });
  }

  void publish() {
    const auto stamp = now();
    const auto steady = steady_time();
    SensorHealthArray report;
    report.header.stamp = stamp;
    DiagnosticArray diagnostics;
    diagnostics.header = report.header;
    for (auto &group : groups_) {
      auto &sensor = report.sensors.emplace_back();
      auto &status = diagnostics.status.emplace_back();
      sensor.name = group.name;
      sensor.online = true;
      sensor.freq_hz = std::numeric_limits<float>::infinity();
      for (auto &stream : group.streams)
        stream.summarize(stamp.nanoseconds(), steady, steady - started_, sensor, status);
      sensor.fresh = sensor.reason.empty();
      status.name = "grasp_hexapod/" + group.name;
      status.level = sensor.fresh ? DiagnosticStatus::OK : DiagnosticStatus::ERROR;
      status.message = sensor.fresh ? "OK" : sensor.reason;
    }
    health_->publish(report);
    diagnostics_->publish(diagnostics);
  }

  std::deque<Group> groups_;
  double started_;
  rclcpp::Publisher<SensorHealthArray>::SharedPtr health_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<Monitor>());
  } catch (const std::exception &e) {
    std::cerr << "sensor_health_monitor: " << e.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
