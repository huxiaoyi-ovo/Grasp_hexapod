import time
import unittest

import rclpy
from geometry_msgs.msg import Twist
from grasp_hexapod_msgs.msg import ModeStatus
from grasp_hexapod_msgs.srv import SwitchMode
from std_msgs.msg import Float64MultiArray, String


class RosTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('probe', namespace=self.ns)
        self.addCleanup(self.node.destroy_node)

    def wait(self, check, timeout=5.):
        deadline = time.monotonic() + timeout
        while not check():
            self.assertLess(time.monotonic(), deadline, str(getattr(self, 'states', [])[-3:]))
            rclpy.spin_once(self.node, timeout_sec=.01)

    def spin(self, duration):
        end = time.monotonic() + duration
        self.wait(lambda: time.monotonic() >= end, duration + 1.)


class ControllerTest(RosTest):
    def setUp(self):
        super().setUp()
        self.states, self.targets = [], []
        self.node.create_subscription(ModeStatus, 'grasp_hexapod/mode_status', self.states.append, 20)
        self.node.create_subscription(Float64MultiArray, 'lf_des',
                                      lambda msg: self.targets.append(tuple(msg.data)), 10)
        self.switch = self.node.create_client(SwitchMode, 'grasp_hexapod/switch_mode')
        self.hold = self.node.create_publisher(String, 'grasp_hexapod/hold_motion', 20)
        self.velocity = self.node.create_publisher(Twist, 'cmd_vel', 1)
        self.moving = self.pausing = False
        self.node.create_timer(.03, self.commands)
        self.wait(lambda: self.switch.service_is_ready() and self.hold.get_subscription_count()
                  and self.velocity.get_subscription_count(), 10)

        # Discovery of switch_mode can precede the six mock feedback streams.
        # Do not start the first action until all six publishers are active.
        if self.ns != 'loss':
            from sensor_msgs.msg import JointState
            counts = dict.fromkeys(('lb', 'lf', 'lm', 'rb', 'rf', 'rm'), 0)

            def sample(leg):
                counts[leg] += 1

            probes = [self.node.create_subscription(JointState, leg + '_pos',
                                                     lambda _, leg=leg: sample(leg), 1)
                      for leg in counts]
            self.wait(lambda: min(counts.values()) >= 3, 10.)
            for sub in probes:
                self.node.destroy_subscription(sub)

    def commands(self):
        if self.pausing:
            self.hold.publish(String(data='pause'))
        if self.moving:
            msg = Twist()
            msg.linear.x = .05
            self.velocity.publish(msg)

    def call(self, mode):
        return self.switch.call_async(SwitchMode.Request(target_mode=mode))

    def result(self, future, success, timeout=8.):
        self.wait(future.done, timeout)
        response = future.result()
        self.assertEqual(response.success, success, response.message)
        return response.message

    def stopped(self):
        self.spin(.15)
        count = len(self.targets)
        self.spin(.3)
        self.assertEqual(len(self.targets), count)


def simulated(ns, **options):
    from ament_index_python.packages import get_package_share_directory
    from pathlib import Path
    from launch import LaunchDescription
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    import launch_testing.actions
    path = Path(get_package_share_directory('grasp_hexapod_bt_control'))
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path / 'launch/control_only.launch.py')),
                                 launch_arguments={'namespace': ns, **options}.items()),
        launch_testing.actions.ReadyToTest(),
    ])
