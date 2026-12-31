"""Exercise the installed BT against the real scheduler with two mock servo boards."""

from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from grasp_hexapod_msgs.msg import EncoderState, ModeStatus, SensorHealthArray, SensorHealth

NS = "hexapod_sim/bt_cancel"


@pytest.mark.launch_test
def generate_test_description():
    def include(package, name, **options):
        path = Path(get_package_share_directory(package)) / "launch" / name
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                        launch_arguments={"namespace": NS, **options}.items())

    return LaunchDescription([
        include("grasp_hexapod_bt_control", "control_only.launch.py"),
        include("grasp_hexapod_bt", "bt.launch.py", enable_tasks="true"),
        launch_testing.actions.ReadyToTest(),
    ])


class TestCancel(unittest.TestCase):
    def test_server_stops_publishing(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node("probe", namespace=NS)
        self.addCleanup(node.destroy_node)
        health = node.create_publisher(SensorHealthArray, "grasp_hexapod/sensor_health", 1)
        encoder = node.create_publisher(EncoderState, "grasp_hexapod/encoder_state", 1)
        command = node.create_publisher(String, "lora/command", 10)
        reports, states, targets, feedback = [], [], [], []
        node.create_subscription(ModeStatus, "grasp_hexapod/mode_status", states.append, 10)
        node.create_subscription(Float64MultiArray, "lf_des", lambda m: targets.append(tuple(m.data)), 10)
        node.create_subscription(JointState, "lf_pos", feedback.append, 1)
        node.create_subscription(String, "lora/status", lambda m: reports.append(m.data), 10)

        def wait(condition, timeout=8.):
            deadline = time.monotonic() + timeout
            while not condition():
                self.assertLess(time.monotonic(), deadline, (states[-3:], reports))
                rclpy.spin_once(node, timeout_sec=.01)

        def spin(duration):
            finish = time.monotonic() + duration
            wait(lambda: time.monotonic() >= finish)

        def feed():
            msg = SensorHealthArray(sensors=[SensorHealth(name=k, online=True, fresh=True)
                                             for k in ("imu", "gps", "rtk", "servo", "mono")])
            msg.header.stamp = node.get_clock().now().to_msg()
            health.publish(msg)
            encoder.publish(EncoderState(header=msg.header, angle=135., landed=True))

        def send(op):
            command.publish(String(data="CMD,HEX," + op + ",NOW"))

        node.create_timer(.05, feed)
        wait(lambda: len(feedback) > 15 and states and command.get_subscription_count()
             and health.get_subscription_count() and encoder.get_subscription_count(), 12.)
        send("RELEASE")
        wait(lambda: len(targets) > 4)
        send("PAUSE")
        wait(lambda: states[-1].status == "paused")
        spin(.15)
        count = len(targets)
        spin(.45)
        self.assertGreater(len(targets), count + 1)
        self.assertEqual(len(set(targets[count:])), 1)
        send("ABORT")
        wait(lambda: states[-1].status == "failed" and reports)
        self.assertIn("ABORT", states[-1].message)
        spin(.1)
        count = len(targets)
        spin(.5)
        self.assertEqual(len(targets), count)
        self.assertEqual(reports, ["STA,HEX,FAILED,0.00,0.00"])
