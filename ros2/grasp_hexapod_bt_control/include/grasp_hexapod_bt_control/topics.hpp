#pragma once

#include <chrono>
#include <set>
#include <stdexcept>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

namespace bt {
inline double steadyNow() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// Load the shared mission defaults once. Explicit ROS 2 parameter overrides win.
inline const YAML::Node& phaseOne() {
  static const auto parameters = YAML::LoadFile(
      ament_index_cpp::get_package_share_directory("grasp_hexapod_bt_control") +
      "/config/phase1_visual.yaml");
  return parameters;
}

template<class T>
T setting(rclcpp::Node& node, const std::string& name, T fallback) {
  return node.declare_parameter<T>(name, phaseOne()[name].as<T>(fallback));
}

class Endpoints {
 public:
  explicit Endpoints(const std::string& ns, bool simulation_only = false)
      : prefix_(ns + "/"), sim_(simulation_only) {}

  void operator()(const std::string& name) {
    if (prefix_ == "//" || (sim_ && prefix_.rfind("/hexapod_sim/", 0) != 0) ||
        name.rfind(prefix_, 0) != 0)
      throw std::invalid_argument((sim_ ? "outside /hexapod_sim namespace: " :
                                          "outside dedicated namespace: ") + name);
    if (!seen_.insert(name).second)
      throw std::invalid_argument("aliased control endpoint: " + name);
  }

 private:
  const std::string prefix_;
  const bool sim_;
  std::set<std::string> seen_;
};

class Topics {
 public:
  explicit Topics(rclcpp::Node& node) {
    const auto path = ament_index_cpp::get_package_share_directory("grasp_hexapod_bt_control")
                      + "/config/mode_topics.yaml";
    config_ = YAML::LoadFile(node.declare_parameter<std::string>("topics_config", path));
  }

  std::string get(const std::string& section, const std::string& key) const {
    return relative(config_[section][key].as<std::string>());
  }

  std::vector<std::string> legs(const std::string& key) const {
    auto names = config_["shared"][key].as<std::vector<std::string>>();
    if (names.size() != 6 || std::set<std::string>(names.begin(), names.end()).size() != 6)
      throw std::invalid_argument(key + " needs six distinct leg topics");
    for (const auto& name : names) relative(name);
    return names;
  }

 private:
  static std::string relative(const std::string& name) {
    if (name.empty() || name.front() == '/') throw std::invalid_argument("relative topic required");
    return name;
  }
  YAML::Node config_;
};
}  // namespace bt
