// 单块九舵机驱动板的 ROS 节点实现。
#include "grasp_hexapod_servo_cpp/servo_side_node.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include <boost/bind.hpp>

#include "grasp_hexapod_servo_cpp/servo_utils.h"

namespace grasp_hexapod_servo_cpp {

namespace {

double secondsSince(std::chrono::steady_clock::time_point start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                       start)
      .count();
}

}  // namespace

std::optional<ServoSideNode::SideConfig> ServoSideNode::getSideConfig(
    const std::string& side) {
  if (side == "left") {
    return SideConfig{"/dev/ttyTHS0",
                      {"lf", "lm", "lb"},
                      {{"lf", {1, 2, 3}}, {"lm", {4, 5, 6}}, {"lb", {7, 8, 9}}},
                      {1, 1, 1, 1, 1, 1, 1, 1, 1}};
  }
  if (side == "right") {
    return SideConfig{"/dev/ttyACM0",
                      {"rf", "rm", "rb"},
                      {{"rf", {10, 11, 12}},
                       {"rm", {13, 14, 15}},
                       {"rb", {16, 17, 18}}},
                      {1, -1, -1, 1, -1, -1, 1, -1, -1}};
  }
  return std::nullopt;
}

std::vector<int> ServoSideNode::loadDirectionsParam(
    ros::NodeHandle& nh_private) {
  // 未配置时使用板默认方向。
  if (!nh_private.hasParam("directions")) {
    return std::vector<int>(getSideConfig(side_)->directions.begin(),
                            getSideConfig(side_)->directions.end());
  }
  // 优先数组形式（如 <rosparam>）；其次字符串形式（如 launch <param>）。
  std::vector<int> directions;
  if (nh_private.getParam("directions", directions)) {
    return directions;
  }
  std::string text;
  if (nh_private.getParam("directions", text)) {
    std::optional<std::vector<int>> parsed = parseDirectionsString(text);
    if (!parsed) {
      throw std::runtime_error("~directions string could not be parsed: " +
                               text);
    }
    return *parsed;
  }
  throw std::runtime_error("~directions must be an int array or a string");
}

void ServoSideNode::loadParams(ros::NodeHandle& nh_private) {
  side_ = nh_private.param<std::string>("side", "left");
  std::transform(side_.begin(), side_.end(), side_.begin(),
                 [](unsigned char c) { return std::tolower(c); });

  std::optional<SideConfig> config = getSideConfig(side_);
  if (!config) {
    throw std::runtime_error("~side must be one of: left, right");
  }
  legs_ = config->legs;
  id_map_ = config->id_map;
  for (const std::string& leg : legs_) {
    for (int servo_id : id_map_[leg]) {
      servo_ids_.push_back(servo_id);
    }
  }

  port_ = nh_private.param<std::string>("port", config->port);
  baudrate_ = nh_private.param("baudrate", 115200);
  servo_rate_hz_ = nh_private.param("servo_rate_hz", 30.0);
  command_duration_ms_ = nh_private.param("command_duration_ms", 33);
  enable_diagnostics_ = nh_private.param("enable_diagnostics", true);
  enable_voltage_read_ = nh_private.param("enable_voltage_read", false);
  sync_to_targets_ = nh_private.param("sync_to_targets", false);
  voltage_report_interval_s_ =
      nh_private.param("voltage_report_interval_s", 2.0);
  if (voltage_report_interval_s_ <= 0.0) {
    throw std::runtime_error("~voltage_report_interval_s must be positive");
  }

  std::vector<int> directions = loadDirectionsParam(nh_private);
  if (!validateDirections(directions, servo_ids_.size())) {
    throw std::runtime_error(
        "~directions length must match servo count and values must be 1 or -1");
  }
  for (size_t i = 0; i < servo_ids_.size(); ++i) {
    directions_[servo_ids_[i]] = directions[i];
  }

  // 夹爪（仅左板支持）：服务路径由 GripperManager 提供，~gripper_* 参数
  // 由其自行读取；本节点只判断本板是否带夹爪。
  if (side_ == "left") {
    const int default_gripper_id = 99;
    if (nh_private.hasParam("gripper_id")) {
      gripper_id_ = nh_private.param("gripper_id", default_gripper_id);
      has_gripper_ = (gripper_id_ > 0);
    } else {
      gripper_id_ = default_gripper_id;
      has_gripper_ = true;
    }
  }
}

ServoSideNode::ServoSideNode(ros::NodeHandle& nh,
                             ros::NodeHandle& nh_private) {
  loadParams(nh_private);

  // 打开串口；失败抛 SerialOpenException，由 main 统一处理（对应 Python raise）。
  control_.reset(new HiwonderServoController(port_, baudrate_));

  // 启动时整块板全部卸力，此时仍可读取舵机位置。
  setBoardPower(false);

  // 夹爪服务路径：启动自检 —— 加载扭矩、判定在线与开合、未打开则打开并复核。
  // 同步阻塞（最坏 ~2.5s），在腿部定时器启动前完成，不影响行走控制时序。
  if (has_gripper_) {
    gripper_manager_.reset(
        new GripperManager(nh, nh_private, control_.get(), gripper_id_));
    gripper_manager_->init();
  }

  for (const std::string& leg : legs_) {
    des_subs_[leg] = nh.subscribe<std_msgs::Float64MultiArray>(
        "/" + leg + "_des", 1,
        boost::bind(&ServoSideNode::onDesired, this, boost::placeholders::_1,
                    leg));
    pos_pubs_[leg] =
        nh.advertise<sensor_msgs::JointState>("/" + leg + "_pos", 1);
  }

  // 电压标签：leg_joint，顺序与 id_map 一致。
  for (const std::string& leg : legs_) {
    const std::array<int, kJointsPerLeg>& ids = id_map_[leg];
    for (int j = 0; j < kJointsPerLeg; ++j) {
      voltage_labels_[ids[j]] = std::string(leg) + "_" + kJointNames[j];
    }
  }

  // 时序窗口从定时器启用前开始，不把启动卸力和 pub/sub 创建计入。
  timing_.window_start = std::chrono::steady_clock::now();
  voltage_next_report_at_ =
      timing_.window_start +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(voltage_report_interval_s_));

  if (sync_to_targets_) {
    loop_thread_ = std::thread(&ServoSideNode::syncLoop, this);
  } else {
    timer_ = nh.createTimer(ros::Duration(1.0 / servo_rate_hz_),
                            &ServoSideNode::controlLoop, this);
  }

  std::ostringstream legs_text;
  std::ostringstream ids_text;
  ids_text << "(";
  for (size_t i = 0; i < legs_.size(); ++i) {
    if (i > 0) {
      legs_text << ",";
    }
    legs_text << legs_[i];
  }
  for (size_t i = 0; i < servo_ids_.size(); ++i) {
    if (i > 0) {
      ids_text << ", ";
    }
    ids_text << servo_ids_[i];
  }
  ids_text << ")";
  ROS_INFO("Servo board ready: side=%s port=%s legs=%s ids=%s rate=%.1fHz"
           " gripper_id=%s sync_to_targets=%s",
           side_.c_str(), port_.c_str(), legs_text.str().c_str(),
           ids_text.str().c_str(), servo_rate_hz_,
           has_gripper_ ? std::to_string(gripper_id_).c_str() : "none",
           sync_to_targets_ ? "true" : "false");
}

ServoSideNode::~ServoSideNode() {
  {
    std::lock_guard<std::mutex> lock(trigger_mutex_);
    stop_loop_ = true;
  }
  trigger_cv_.notify_all();
  if (loop_thread_.joinable()) {
    loop_thread_.join();
  }
}

void ServoSideNode::setBoardPower(bool enabled) {
  const uint8_t status = enabled ? 1 : 0;
  for (int servo_id : servo_ids_) {
    control_->unloadServo(servo_id, status);
  }
  power_on_ = enabled;
  ROS_INFO("Servo board %s power: %s", side_.c_str(),
           enabled ? "ON" : "OFF");
}

void ServoSideNode::onDesired(
    const std_msgs::Float64MultiArray::ConstPtr& message,
    const std::string& leg) {
  const std::vector<double>& data = message->data;

  // 接口固定为 10 个元素，避免上下游对数组含义理解不同。
  if (data.size() != kDesiredMessageSize) {
    ROS_WARN_THROTTLE(1.0, "/%s_des must contain 10 values, got %zu",
                      leg.c_str(), data.size());
    return;
  }

  const double power = data[0];
  const std::array<double, kJointsPerLeg> target = {data[1], data[2], data[3]};

  if (power != 0.0 && power != 1.0) {
    ROS_WARN_THROTTLE(1.0, "/%s_des power must be 0 or 1", leg.c_str());
    return;
  }
  if (!std::isfinite(target[0]) || !std::isfinite(target[1]) ||
      !std::isfinite(target[2])) {
    ROS_WARN_THROTTLE(1.0, "/%s_des contains non-finite position",
                      leg.c_str());
    return;
  }

  bool first_message = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    first_message = !leg_targets_[leg].received;
    leg_targets_[leg].pos = target;
    leg_targets_[leg].power_request = (power != 0.0);
    leg_targets_[leg].received = true;
  }
  if (first_message) {
    ROS_INFO("Received first target for %s", leg.c_str());
  }
  if (sync_to_targets_) {
    bool all_fresh = false;
    {
      std::lock_guard<std::mutex> lock(trigger_mutex_);
      fresh_legs_.insert(leg);
      all_fresh = (fresh_legs_.size() == legs_.size());
    }
    if (all_fresh) {
      trigger_cv_.notify_one();
    }
  }

  // data[4:7] 是预留的目标速度；LX-15D 当前通过 command_duration_ms 控制
  // 运动时间，第一版实机控制不使用速度字段。
}

std::optional<int> ServoSideNode::readPositionWithRetry(int servo_id) {
  // 读取失败只追加一次即时重试，仍失败则跳过本腿本周期反馈。
  std::optional<uint16_t> position = control_->getServoPosition(servo_id);
  if (!position) {
    timing_.read_retries[servo_id]++;
    position = control_->getServoPosition(servo_id);
    if (!position) {
      timing_.read_failures[servo_id]++;
    }
  }
  return position;
}

void ServoSideNode::publishLeg(const std::string& leg,
                               const std::vector<double>& positions) {
  sensor_msgs::JointState message;
  message.header.stamp = ros::Time::now();
  message.name = {leg + "_thigh_joint", leg + "_knee_joint",
                  leg + "_ankle_joint"};
  message.position = positions;
  pos_pubs_[leg].publish(message);
}

void ServoSideNode::controlLoop(const ros::TimerEvent&) { runControlCycle(); }

void ServoSideNode::syncLoop() {
  // 控制器每拍连发六条腿的目标；本板三条腿都到齐就立刻写，省掉独立定时器
  // 的 0–1 拍相位等待（平均约半拍）。目标停发时（启动前、控制器退出）按
  // servo_rate_hz 兜底循环，反馈照常发布。刚有过触发时兜底放宽到 1.5 拍，
  // 避免兜底抢在下一拍目标前面空转一圈、把真正的写入推迟。
  using Clock = std::chrono::steady_clock;
  const Clock::duration period =
      std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(1.0 / servo_rate_hz_));
  const Clock::duration relaxed = period + period / 2;
  const Clock::duration recent_window = std::chrono::milliseconds(500);
  Clock::time_point last_trigger = Clock::time_point::min();
  Clock::time_point deadline = Clock::now() + period;

  while (ros::ok()) {
    bool triggered = false;
    {
      std::unique_lock<std::mutex> lock(trigger_mutex_);
      triggered = trigger_cv_.wait_until(lock, deadline, [this] {
        return stop_loop_ || fresh_legs_.size() == legs_.size();
      });
      if (stop_loop_) {
        return;
      }
      fresh_legs_.clear();
    }
    const Clock::time_point started_at = Clock::now();
    if (triggered) {
      last_trigger = started_at;
    }
    runControlCycle();
    const bool recent = last_trigger != Clock::time_point::min() &&
                        started_at - last_trigger < recent_window;
    deadline = started_at + (recent ? relaxed : period);
  }
}

void ServoSideNode::runControlCycle() {
  const std::chrono::steady_clock::time_point started_at =
      std::chrono::steady_clock::now();

  // 回调只更新缓存；串口操作期间不持有缓存锁。
  std::map<std::string, LegTarget> snapshot;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot = leg_targets_;
  }

  std::vector<bool> received;
  std::vector<bool> power_request;
  for (const std::string& leg : legs_) {
    received.push_back(snapshot[leg].received);
    power_request.push_back(snapshot[leg].power_request);
  }
  const bool requested_on = computeRequestedOn(received, power_request);

  try {
    if (requested_on != power_on_) {
      setBoardPower(requested_on);
    }

    // 一、优先写入最新目标，避免反馈读取占用本周期命令延迟。
    if (power_on_) {
      for (const std::string& leg : legs_) {
        const std::array<int, kJointsPerLeg>& ids = id_map_[leg];
        const std::array<double, kJointsPerLeg>& target = snapshot[leg].pos;
        for (int j = 0; j < kJointsPerLeg; ++j) {
          const int pulse = radToServo(target[j], directions_[ids[j]]);
          control_->setServoPosition(ids[j], pulse, command_duration_ms_);
        }
      }
    }

    // 二、一条腿三个位置都有效时才发布一帧带时间戳的反馈。
    for (const std::string& leg : legs_) {
      std::vector<double> read_positions;
      const std::array<int, kJointsPerLeg>& ids = id_map_[leg];
      for (int j = 0; j < kJointsPerLeg; ++j) {
        std::optional<int> raw = readPositionWithRetry(ids[j]);
        if (!raw) {
          read_positions.clear();
          break;
        }
        read_positions.push_back(servoToRad(*raw, directions_[ids[j]]));
      }
      if (read_positions.empty()) {
        ROS_WARN_THROTTLE(1.0, "Servo feedback unavailable: %s",
                          leg.c_str());
        continue;
      }
      publishLeg(leg, read_positions);
    }
    // 夹爪位置不再周期读取：空闲零串口读（见 gripper_manager 的服务路径）。
  } catch (const serial::SerialException& e) {
    ROS_ERROR_THROTTLE(1.0, "Serial error in control loop: %s", e.what());
  } catch (const serial::IOException& e) {
    ROS_ERROR_THROTTLE(1.0, "Serial error in control loop: %s", e.what());
  }

  if (enable_voltage_read_) {
    updateVoltageDiagnostics();
  }
  if (enable_diagnostics_) {
    recordTimingDiagnostics(started_at);
  }
}

void ServoSideNode::updateVoltageDiagnostics() {
  const std::chrono::steady_clock::time_point now =
      std::chrono::steady_clock::now();
  if (voltage_pending_ids_.empty()) {
    if (now < voltage_next_report_at_) {
      return;
    }
    for (int servo_id : servo_ids_) {
      voltage_pending_ids_.push_back(servo_id);
    }
    voltage_samples_mv_.clear();
    voltage_next_report_at_ =
        now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                  std::chrono::duration<double>(voltage_report_interval_s_));
  }

  // 每个控制周期最多读一个电压，避免一次连读九个占用总线。
  const int servo_id = voltage_pending_ids_.front();
  voltage_pending_ids_.pop_front();
  std::optional<uint16_t> voltage_mv = control_->getServoVoltage(servo_id);
  if (voltage_mv) {
    voltage_samples_mv_[servo_id] = *voltage_mv;
  }

  if (!voltage_pending_ids_.empty()) {
    return;
  }

  // 九路全部读取完成，统一输出。
  std::ostringstream values;
  for (size_t i = 0; i < servo_ids_.size(); ++i) {
    if (i > 0) {
      values << " ";
    }
    const int sample_id = servo_ids_[i];
    auto it = voltage_samples_mv_.find(sample_id);
    if (it == voltage_samples_mv_.end()) {
      values << voltage_labels_[sample_id] << "(ID" << sample_id << ")=N/A";
    } else {
      values << voltage_labels_[sample_id] << "(ID" << sample_id << ")="
             << std::fixed << std::setprecision(2) << (it->second / 1000.0)
             << "V";
    }
  }
  ROS_INFO("Servo voltage: side=%s %s", side_.c_str(),
           values.str().c_str());
}

std::string ServoSideNode::timingCountsText(
    const std::map<int, long>& counts) const {
  std::ostringstream out;
  bool first = true;
  for (const auto& entry : counts) {
    if (!entry.second) {
      continue;
    }
    if (!first) {
      out << ",";
    }
    out << entry.first << "=" << entry.second;
    first = false;
  }
  return first ? std::string("none") : out.str();
}

void ServoSideNode::recordTimingDiagnostics(
    std::chrono::steady_clock::time_point started_at) {
  const double elapsed = secondsSince(started_at);
  timing_.callbacks++;
  timing_.max_loop_s = std::max(timing_.max_loop_s, elapsed);
  if (elapsed > 1.0 / servo_rate_hz_) {
    timing_.overruns++;
  }

  const double window_elapsed = secondsSince(timing_.window_start);
  if (window_elapsed < 1.0) {
    return;
  }

  ROS_INFO("Servo timing: side=%s actual_hz=%.2f max_loop_ms=%.3f "
           "overruns=%ld retries=%s failures=%s",
           side_.c_str(), timing_.callbacks / window_elapsed,
           timing_.max_loop_s * 1000.0, timing_.overruns,
           timingCountsText(timing_.read_retries).c_str(),
           timingCountsText(timing_.read_failures).c_str());

  timing_.window_start = std::chrono::steady_clock::now();
  timing_.callbacks = 0;
  timing_.max_loop_s = 0.0;
  timing_.overruns = 0;
  timing_.read_retries.clear();
  timing_.read_failures.clear();
}

}  // namespace grasp_hexapod_servo_cpp
