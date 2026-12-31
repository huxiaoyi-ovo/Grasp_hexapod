#include "grasp_hexapod_bt_control/mission.hpp"

#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <gtest/gtest.h>
#include <sensor_msgs/msg/imu.hpp>
#include <limits>
#include <thread>

namespace bt {
using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseStamped;
using Boundary = geometry_msgs::msg::PolygonStamped;
using Imu = sensor_msgs::msg::Imu;

class NavigationStateTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    rclcpp::NodeOptions options;
    options.append_parameter_override("require_climb_monitor", true);
    options.append_parameter_override("max_boundary_age", .2);  // Expire before the poses in the clock test.
    node = std::make_shared<rclcpp::Node>("navigation_probe", "/hexapod_sim/state_test", options);
    const Topics topics(*node);
    navigation = std::make_unique<Navigation>(*node, topics);
    executor.add_node(node);
    base = node->create_publisher<Pose>(topics.get("shared", "base_pose"), 1);
    object = node->create_publisher<Pose>(topics.get("shared", "xiaolan_pose"), 1);
    boundary = node->create_publisher<Boundary>(topics.get("shared", "pv_boundary"), 1);
    imu = node->create_publisher<Imu>(topics.get("shared", "imu"), 1);
    pose.header.frame_id = "pv_map";
    pose.pose.orientation.w = 1.;
    polygon.polygon.points.resize(3);
    polygon.polygon.points[1].x = 1.f;
    polygon.polygon.points[2].y = 1.f;
    measurement.orientation.w = 1.;
    const auto deadline = steadyNow() + 5.;
    while (!base->get_subscription_count() || !object->get_subscription_count() ||
           !boundary->get_subscription_count() || !imu->get_subscription_count()) {
      ASSERT_LT(steadyNow(), deadline);
      spin();
    }
    refresh();
    ASSERT_TRUE(navigation->snapshot(now()).valid);
    ASSERT_TRUE(navigation->imuValid(now()));
  }

  double now() { return node->now().seconds(); }

  void spin() {
    for (int i = 0; i < 4; ++i) {
      std::this_thread::sleep_for(3ms);
      executor.spin_some();
    }
  }

  void refresh() {
    pose.header.stamp = node->now();
    polygon.header = pose.header;
    measurement.header.stamp = pose.header.stamp;
    base->publish(pose);
    object->publish(pose);
    boundary->publish(polygon);
    imu->publish(measurement);
    spin();
  }

  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::unique_ptr<Navigation> navigation;
  rclcpp::Publisher<Pose>::SharedPtr base, object;
  rclcpp::Publisher<Boundary>::SharedPtr boundary;
  rclcpp::Publisher<Imu>::SharedPtr imu;
  Pose pose;
  Boundary polygon;
  Imu measurement;
};

TEST_F(NavigationStateTest, BadPoseRevokesCacheWithoutMovingWatermark) {
  for (auto source : {base, object}) {
    auto bad = pose;
    ++bad.header.stamp.sec;
    source->publish(bad);
    spin();
    EXPECT_FALSE(navigation->snapshot(now(), false).valid);
    source->publish(pose);  // Still a duplicate even after the bad packet.
    spin();
    EXPECT_FALSE(navigation->snapshot(now(), false).valid);
    refresh();
    EXPECT_TRUE(navigation->snapshot(now()).valid);
  }
}

TEST_F(NavigationStateTest, BoundaryRequiredOnlyForApproach) {
  auto bad = polygon;
  bad.header.stamp = node->now();
  bad.polygon.points[2].y = 0.f;
  boundary->publish(bad);
  spin();
  EXPECT_FALSE(navigation->snapshot(now()).valid);
  EXPECT_TRUE(navigation->snapshot(now(), false).valid);
  EXPECT_NO_THROW(navigation->requireMonitorInputs(now()));
  boundary->publish(polygon);
  spin();
  EXPECT_FALSE(navigation->snapshot(now()).valid);
  refresh();
  EXPECT_TRUE(navigation->snapshot(now()).valid);
}

TEST_F(NavigationStateTest, InvalidImuAndThreeSourceSkew) {
  auto bad = measurement;
  bad.header.stamp = node->now();
  bad.angular_velocity.x = std::numeric_limits<double>::quiet_NaN();
  imu->publish(bad);
  spin();
  EXPECT_FALSE(navigation->imuValid(now()));
  EXPECT_THROW(navigation->requireMonitorInputs(now()), std::runtime_error);
  imu->publish(measurement);
  spin();
  EXPECT_FALSE(navigation->imuValid(now()));
  refresh();
  EXPECT_NO_THROW(navigation->requireMonitorInputs(now()));
  std::this_thread::sleep_for(220ms);
  measurement.header.stamp = node->now();
  imu->publish(measurement);
  spin();
  EXPECT_TRUE(navigation->snapshot(now(), false).valid);
  EXPECT_TRUE(navigation->imuValid(now()));
  EXPECT_THROW(navigation->requireMonitorInputs(now()), std::runtime_error);
}

TEST_F(NavigationStateTest, ReceiptExpiryWithFrozenMeasurementClock) {
  const auto frozen = now();
  std::this_thread::sleep_for(230ms);
  EXPECT_FALSE(navigation->imuValid(frozen));
  EXPECT_FALSE(navigation->snapshot(frozen).valid);
  EXPECT_TRUE(navigation->snapshot(frozen, false).valid);
  std::this_thread::sleep_for(300ms);
  EXPECT_FALSE(navigation->snapshot(frozen, false).valid);
  refresh();
  EXPECT_TRUE(navigation->snapshot(now()).valid);
  EXPECT_TRUE(navigation->imuValid(now()));
}
}  // namespace bt
