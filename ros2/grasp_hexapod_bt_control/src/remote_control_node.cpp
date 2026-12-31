#include "grasp_hexapod_bt_control/safety.hpp"
#include "grasp_hexapod_bt_control/topics.hpp"

#include <grasp_hexapod_msgs/srv/switch_mode.hpp>
#include <grasp_hexapod_msgs/srv/gripper_act.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/string.hpp>

#include <map>
#include <optional>

namespace bt {
using Switch = grasp_hexapod_msgs::srv::SwitchMode;
using Grip = grasp_hexapod_msgs::srv::GripperAct;
using Joy = sensor_msgs::msg::Joy;
using Hold = std_msgs::msg::String;

class Remote : public rclcpp::Node {
 public:
  Remote() : Node("remote_control_node", "/hexapod_sim") {
    const Topics topics(*this);
    speed_ = declare_parameter("max_linear_speed", .2);
    yaw_ = declare_parameter("max_yaw_rate", .955);
    if (!(speed_ > 0. && yaw_ > 0. && std::isfinite(speed_) && std::isfinite(yaw_)))
      throw std::invalid_argument("invalid remote speed");
    switch_ = create_client<Switch>(topics.get("services", "switch_mode"));
    grip_ = create_client<Grip>(topics.get("services", "gripper_act"));
    pub_ = create_publisher<Twist>(topics.get("walk", "cmd_vel"), 1);
    joy_ = create_subscription<Joy>(topics.get("remote", "joy"), rclcpp::SensorDataQoS(),
        [this](Joy::ConstSharedPtr msg) { receive(*msg); });
    Endpoints verify(get_namespace());
    verify(joy_->get_topic_name());
    verify(pub_->get_topic_name());
    const auto hold_topic = topics.get("bt", "hold_motion");
    verify(get_node_topics_interface()->resolve_topic_name(hold_topic));
    verify(switch_->get_service_name());
    verify(grip_->get_service_name());
    semantic_ = get_node_topics_interface()->resolve_topic_name("grasp_hexapod/remote_cmd");
    verify(semantic_);
    hold_ = create_publisher<Hold>(hold_topic, 1);
    timer_ = create_wall_timer(std::chrono::duration<double>(1. / 30.), [this]() {
      if (!active()) return;
      pub_->publish(twist_);
      if (start_ > 0. && steadyNow() - start_ >= 2.) {
        start_ = 0.;
        begin({"home", "spin_search", "approach", "climb", "dock"});
      }
    });
  }

 private:
  void disarm() {
    if (last_ == 0.) return;
    last_ = start_ = 0.;
    twist_ = Twist();
    pub_->publish(twist_);  // One stop, then let the walk watchdog expire.
    previous_.clear();
    dpad_ = 0;
    sequence_.clear();
    ++generation_;
    if (!pending_.empty()) {
      Hold stop;
      stop.data = "ABORT";
      hold_->publish(stop);
      for (const auto& entry : pending_) switch_->remove_pending_request(entry.second);
      pending_.clear();
    }
    if (grip_id_) {
      grip_->remove_pending_request(*grip_id_);
      grip_id_.reset();
    }
  }

  bool directOnly() {
    if (count_publishers(semantic_) == 0) return true;
    disarm();
    return false;
  }

  bool fresh(int64_t t) const {
    return last_ != 0. && steadyNow() - last_ <= .2 &&
           t >= last_stamp_ && t - last_stamp_ <= 200000000LL;
  }

  bool active() {
    if (!directOnly()) return false;
    if (!fresh(now().nanoseconds())) {
      disarm();
      return false;
    }
    return true;
  }

  void receive(const Joy& joy) {
    if (!directOnly()) return;
    const auto t = now().nanoseconds();
    // The first frame after a gap can arrive before the watchdog timer runs.
    if (!fresh(t)) disarm();
    const int64_t stamp = static_cast<int64_t>(joy.header.stamp.sec) * 1000000000LL + joy.header.stamp.nanosec;
    if (stamp <= last_stamp_ || stamp > t || t - stamp > 200000000LL ||
        joy.header.stamp.nanosec >= 1000000000U || joy.axes.size() < 4 || joy.buttons.size() < 5 ||
        !std::all_of(joy.axes.begin(), joy.axes.end(),
                     [](float x) { return std::isfinite(x) && std::abs(x) <= 1.f; }) ||
        !std::all_of(joy.buttons.begin(), joy.buttons.end(), [](int x) { return x == 0 || x == 1; })) {
      disarm();
      return;
    }
    last_stamp_ = stamp;
    auto axis = [&](size_t i) { return i < joy.axes.size() ? joy.axes[i] : 0.f; };
    if (last_ == 0. && (axis(0) || axis(1) || axis(3) || axis(6) ||
        std::any_of(joy.buttons.begin(), joy.buttons.end(), [](int x) { return x != 0; }))) return;
    last_ = steadyNow();
    auto down = [&](size_t i) { return i < joy.buttons.size() && joy.buttons[i] != 0; };
    auto edge = [&](size_t i) { return down(i) && (i >= previous_.size() || !previous_[i]); };
    Twist input;
    input.linear.x = axis(1) * speed_;
    input.linear.y = -axis(0) * speed_;
    input.angular.z = axis(3) * yaw_;
    const auto v = command(input, speed_, yaw_);
    twist_.linear.y = v[0];
    twist_.linear.x = v[1];
    twist_.angular.z = v[3];
    pub_->publish(twist_);
    if (!down(7)) start_ = 0.;
    if (edge(7)) start_ = last_;
    if (edge(1)) begin({"home"});
    else if (edge(0)) begin({"walk"});
    else if (edge(2)) begin({"climb"});
    else if (edge(3)) begin({"dock"});
    else if (edge(4)) begin({"spin_search", "approach"});
    if (last_ == 0.) return;  // send() may have detected a takeover.
    previous_ = joy.buttons;
    const int dpad = axis(6) > .5 ? 1 : (axis(6) < -.5 ? -1 : 0);
    if (dpad && dpad != dpad_ && !grip_id_ && grip_->service_is_ready()) {
      auto req = std::make_shared<Grip::Request>();
      req->action = dpad > 0 ? "open" : "clamp";
      auto pending = grip_->async_send_request(req, [this](rclcpp::Client<Grip>::SharedFuture f) {
        grip_id_.reset();
        if (!f.get()->success) RCLCPP_WARN(get_logger(), "Gripper: %s", f.get()->message.c_str());
      });
      grip_id_ = pending.request_id;
    }
    dpad_ = dpad;
  }

  void begin(std::vector<std::string> modes) {
    start_ = 0.;
    sequence_ = std::move(modes);
    ++generation_;
    send(0);
  }

  void send(size_t index) {
    // A delayed service response is not authority to advance without fresh Joy.
    if (!active() || index >= sequence_.size()) return;
    if (!switch_->service_is_ready() || pending_.size() >= 4) {
      RCLCPP_WARN(get_logger(), "Mode service unavailable or busy");
      return;
    }
    auto request = std::make_shared<Switch::Request>();
    request->target_mode = sequence_[index];
    const auto generation = generation_;
    auto pending = switch_->async_send_request(request, [this, index, generation](rclcpp::Client<Switch>::SharedFuture f) {
      pending_.erase(generation);
      if (generation != generation_) return;
      if (f.get()->success) send(index + 1);
      else RCLCPP_WARN(get_logger(), "Mode: %s", f.get()->message.c_str());
    });
    pending_[generation] = pending.request_id;
  }

  std::string semantic_;
  std::vector<int32_t> previous_;
  std::vector<std::string> sequence_;
  uint64_t generation_ = 0;
  // Each generation issues its next request only after completing the previous one.
  std::map<uint64_t, int64_t> pending_;
  std::optional<int64_t> grip_id_;
  int dpad_ = 0;
  double last_ = 0., start_ = 0., speed_, yaw_;
  int64_t last_stamp_ = 0;
  Twist twist_;
  rclcpp::Subscription<Joy>::SharedPtr joy_;
  rclcpp::Publisher<Twist>::SharedPtr pub_;
  rclcpp::Publisher<Hold>::SharedPtr hold_;
  rclcpp::Client<Switch>::SharedPtr switch_;
  rclcpp::Client<Grip>::SharedPtr grip_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace bt

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<bt::Remote>());
  rclcpp::shutdown();
  return 0;
}
