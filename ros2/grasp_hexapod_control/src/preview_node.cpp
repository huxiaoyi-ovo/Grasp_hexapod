#include <chrono>
#include <memory>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <grasp_hexapod_msgs/msg/mode_status.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "grasp_hexapod_control_cpp/control.h"

namespace core = grasp_hexapod_control_cpp;
using grasp_hexapod_msgs::msg::ModeStatus;
using sensor_msgs::msg::JointState;

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("preview_node", "/grasp_hexapod_preview");
  const auto config =
      ament_index_cpp::get_package_share_directory("grasp_hexapod_control") + "/config/";
  constexpr double dt = 1.0 / 30.0;
  core::GraspController controller(dt, false, false,
      {config + "climb_compact.json", config + "workspace_bounds.csv"});
  auto feedback = controller.q_init;

  // Only a fixed software demo can drive this loop. There is no command input.
  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  const bool walk = node->declare_parameter<bool>("demo_walk", false, startup_only);
  const Eigen::Vector4d command(0.0, walk ? 0.08 : 0.0, 0.0, 0.0);
  auto joints_pub = node->create_publisher<JointState>("joint_states", 10);
  auto status_pub = node->create_publisher<ModeStatus>("mode_status", 10);
  ModeStatus status;
  status.mode = walk ? "demo_walk" : "stand";
  status.status = "running";
  status.message = "Offline preview with ideal joint feedback";

  JointState joints;
  // The CAD export starts with lf, the controller with lb. Pair by controller name.
  for (const auto* leg : core::kLegNames) {
    for (const auto* joint : core::kJointNames) {
      joints.name.push_back(std::string(leg) + "_" + joint + "_joint");
    }
  }
  joints.position.resize(joints.name.size());

  auto timer = node->create_wall_timer(std::chrono::duration<double>(dt), [&]() {
    feedback = controller.update(feedback, command);
    std::size_t i = 0;
    for (const auto& leg : feedback) {
      for (int joint = 0; joint < core::kJointCount; ++joint) {
        joints.position[i++] = leg[joint];
      }
    }
    joints.header.stamp = node->now();
    status.header.stamp = joints.header.stamp;
    joints_pub->publish(joints);
    status_pub->publish(status);
  });
  RCLCPP_INFO(node->get_logger(), "Offline preview at 30 Hz: %s", status.mode.c_str());
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
