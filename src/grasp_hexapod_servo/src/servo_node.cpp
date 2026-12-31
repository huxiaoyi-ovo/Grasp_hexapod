#include "board.hpp"
#include "serial.hpp"

#include <memory>
#include <thread>
#include <set>
#include <grasp_hexapod_msgs/srv/gripper_act.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/version.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace servo {
using namespace std::chrono_literals;
using Desired = std_msgs::msg::Float64MultiArray;
using Feedback = sensor_msgs::msg::JointState;
using Act = grasp_hexapod_msgs::srv::GripperAct;

class ServoNode : public rclcpp::Node {
 public:
  ServoNode() : Node("servo_node", "/hexapod_sim"),
      board_(Board::forSide(startup<std::string>("side", "left"))),
      commands_(board_), pose_(board_.stand()) {
    const auto backend = startup<std::string>("backend", "mock");
    const auto port = startup<std::string>("port", "");
    const bool enabled = startup<bool>("enable_hardware", false);
    if (startup<bool>("sync_to_targets", false)) schedule_.emplace();
    duration_ = startup<int>("command_duration_ms", 33);
    if (duration_ < 1 || duration_ > 30000) throw std::invalid_argument("invalid command_duration_ms");
    for (int i = 0; i < 3; ++i) {
      const auto& leg = board_.legs[i];
      feedback_[i] = create_publisher<Feedback>(leg + "_pos", 1);
      desired_[i] = create_subscription<Desired>(
          leg + "_des", 1, [this, i](Desired::ConstSharedPtr msg, const rclcpp::MessageInfo& info) {
            // Headerless joint targets. Check DDS transport age if available,
            // then enforce the remaining lifetime with a steady clock.
            const auto source_ns = info.get_rmw_message_info().source_timestamp;
            const auto age = source_ns > 0
                ? std::chrono::nanoseconds(rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() - source_ns)
                : 0ns;
            if (age > kMaxAge || age < -kMaxAge || msg->layout.data_offset != 0 ||
                !commands_.accept(i, msg->data, Clock::now() - std::max(age, 0ns))) {
              commands_.clear();
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Invalid or stale board target");
            } else if (schedule_ && commands_.ready(Clock::now())) {
              tick();
            }
          });
    }
    if (board_.first_id == 1) {
      // The service waits for readback. Keep leg feedback running independently.
      gripper_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
#if RCLCPP_VERSION_MAJOR >= 28
      const auto qos = rclcpp::ServicesQoS();
#else
      const auto qos = rmw_qos_profile_services_default;
#endif
      service_ = create_service<Act>("grasp_hexapod/gripper_act",
          [this](Act::Request::SharedPtr request, Act::Response::SharedPtr response) {
            operate(request->action, *response);
          }, qos, gripper_group_);
    }
    // Validate both boards together, including aliases across left/right
    // commands and feedback. No I/O is permitted before this check.
    const std::string prefix = std::string(get_namespace()) + "/";
    std::set<std::string> endpoints;
    auto verify = [&](const std::string& name) {
      if (prefix == "//" || name.rfind(prefix, 0) != 0 || !endpoints.insert(name).second)
        throw std::invalid_argument("outside or aliased servo endpoint: " + name);
    };
    for (const auto& leg : core::kLegNames) {
      for (auto suffix : {"_pos", "_des"})
        verify(get_node_topics_interface()->resolve_topic_name(std::string(leg) + suffix));
    }
    if (service_) verify(service_->get_service_name());

    if (backend == "serial") {
      if (!permitsSerialWrites(get_namespace())) {
        throw std::invalid_argument("serial access requires an explicit non-simulation namespace");
      }
      serial_ = std::make_unique<Serial>(port, enabled);
    } else if (backend != "mock" || enabled || !port.empty()) {
      throw std::invalid_argument("use backend=serial with an explicit port for hardware");
    }

    // Target subscriptions and timer both use the default mutually exclusive group.
    if (schedule_) timer_ = create_wall_timer(1ms, [this]() { tick(); });
    else timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / 30.0), [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "Board %s: %s", board_.legs[0].c_str(),
        !serial_ ? "mock" : (enabled ? "serial writes enabled" : "serial read-only"));
  }

 private:
  template<class T> T startup(const std::string& key, T value) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(key, value, descriptor);
  }

  void actOnBatch(Clock::time_point now) {
    const auto action = commands_.take(now);
    if (action == Commands::Action::None || (serial_ && !serial_->writable())) return;
    if (action == Commands::Action::Unload) {
      if (serial_) {
        for (int i = 0; i < 9; ++i) serial_->power(board_.first_id + i, false);
      }
      loaded_ = false;
      return;
    }
    if (!serial_) {
      pose_ = commands_.pose;
      return;
    }
    // Do not start or resume motion without a recent complete board read.
    if (!last_complete_ || now - *last_complete_ > kMaxAge) return;
    if (!loaded_) {
      for (int i = 0; i < 9; ++i) serial_->power(board_.first_id + i, true);
      loaded_ = true;
    }
    for (int i = 0; i < 9; ++i) {
      const int pulse = lx::radToServo(commands_.pose[i], board_.directions[i % 3]);
      serial_->move(board_.first_id + i, pulse, duration_);
    }
  }

  std::optional<int> readPulse(int id) {
    auto pulse = serial_->position(id);
    if (!pulse) pulse = serial_->position(id);
    return pulse;
  }

  void tick() {
    const auto now_steady = Clock::now();
    if (schedule_ && !schedule_->due(now_steady, commands_.ready(now_steady))) return;
    try {
      actOnBatch(now_steady);
      last_complete_.reset();
      const auto started = Clock::now();
      bool complete = true;
      for (int leg = 0; leg < 3; ++leg) {
        Feedback msg;
        for (int j = 0; j < 3; ++j) {
          const int i = leg * 3 + j;
          if (serial_) {
            const auto pulse = readPulse(board_.first_id + i);
            if (!pulse) {
              complete = false;
              break;
            }
            pose_[i] = lx::servoToRad(*pulse, board_.directions[j]);
          }
          msg.name.push_back(board_.legs[leg] + "_" + core::kJointNames[j] + "_joint");
          msg.position.push_back(pose_[i]);
        }
        if (msg.position.size() == 3) {
          msg.header.stamp = now();
          feedback_[leg]->publish(msg);
        }
      }
      if (complete) last_complete_ = started;
    } catch (const std::exception& ex) {
      last_complete_.reset();
      commands_.clear();
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Board I/O failed: %s", ex.what());
    }
  }

  void operate(const std::string& action, Act::Response& response) {
    std::unique_lock<std::mutex> lock(operation_, std::try_to_lock);
    if (!lock) {
      response.message = "busy";
      return;
    }
    if (action != "open" && action != "clamp") {
      response.message = "unknown action (open|clamp)";
      return;
    }
    if (serial_ && !serial_->writable()) {
      response.message = "serial read-only";
      return;
    }
    if (action == "clamp" && gripper_.restricted) {
      response.message = "restricted: open first";
      return;
    }
    const int goal = action == "open" ? Gripper::open : Gripper::clamp;
    gripper_.large = 0;
    try {
      auto read = [this]() -> std::optional<int> {
        if (serial_) return readPulse(Gripper::id);
        return mock_gripper_;
      };
      auto pulse = read();
      if (!pulse) {
        response.message = "offline";
        return;
      }
      if (serial_) serial_->power(Gripper::id, true);
      if (std::abs(*pulse - goal) > 20) {
        if (serial_) {
          serial_->move(Gripper::id, goal, Gripper::duration_ms);
          std::this_thread::sleep_for(std::chrono::milliseconds(Gripper::duration_ms));
        } else {
          mock_gripper_ = goal;
        }
      } else {
        gripper_.check(*pulse, goal);
        response.success = true;
        response.message = "already at pulse " + std::to_string(*pulse);
        return;
      }
      for (int i = 0; i < Gripper::polls && rclcpp::ok(); ++i) {
        if (serial_) std::this_thread::sleep_for(500ms);
        pulse = read();
        if (!pulse) {
          response.message = "lost position feedback";
          return;
        }
        const auto result = gripper_.check(*pulse, goal);
        if (result == Gripper::Verdict::Reached) {
          response.success = true;
          response.message = action + " at pulse " + std::to_string(*pulse);
          return;
        }
        if (result == Gripper::Verdict::Restricted) {
          response.message = "restricted: four large clamp deviations";
          return;
        }
      }
      response.message = "position verification timeout";
    } catch (const std::exception& ex) {
      response.message = ex.what();
    }
  }

  Board board_;
  Commands commands_;
  Pose pose_;
  std::unique_ptr<Serial> serial_;
  bool loaded_ = false;
  int duration_;
  std::optional<TargetSchedule> schedule_;
  std::optional<Clock::time_point> last_complete_;
  std::array<rclcpp::Publisher<Feedback>::SharedPtr, 3> feedback_;
  std::array<rclcpp::Subscription<Desired>::SharedPtr, 3> desired_;
  rclcpp::TimerBase::SharedPtr timer_;
  Gripper gripper_;
  int mock_gripper_ = Gripper::open;
  std::mutex operation_;
  rclcpp::CallbackGroup::SharedPtr gripper_group_;
  rclcpp::Service<Act>::SharedPtr service_;
};
}  // namespace servo

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<servo::ServoNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception& ex) {
    RCLCPP_ERROR(rclcpp::get_logger("servo_node"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
