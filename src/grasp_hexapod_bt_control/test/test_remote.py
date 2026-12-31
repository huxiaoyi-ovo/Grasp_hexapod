from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from grasp_hexapod_msgs.msg import RemoteCmd
from grasp_hexapod_msgs.srv import GripperAct, SwitchMode
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import pytest
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import Joy
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).parent))
from support import RosTest

NS = 'hexapod_sim/routing'


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='grasp_hexapod_bt_control', executable='remote_control_node', namespace=NS),
        launch_testing.actions.ReadyToTest(),
    ])


class TestRemote(RosTest):
    ns = NS

    def setUp(self):
        super().setUp()
        self.modes, self.grips, self.twists, self.holds = [], [], [], []
        self.pause, self.fail = False, False
        self.pending = []

        async def switch(req, res):
            self.modes.append(req.target_mode)
            if self.pause:
                future = Future()
                self.pending.append(future)
                await future
            res.success = not self.fail
            return res

        def grip(req, res):
            self.grips.append(req.action)
            res.success = True
            return res

        self.node.create_service(SwitchMode, 'grasp_hexapod/switch_mode', switch,
                                 callback_group=ReentrantCallbackGroup())
        self.node.create_service(GripperAct, 'grasp_hexapod/gripper_act', grip)
        self.node.create_subscription(Twist, 'cmd_vel', self.twists.append, 10)
        self.node.create_subscription(String, 'grasp_hexapod/hold_motion',
                                      lambda msg: self.holds.append(msg.data), 10)
        self.joy = self.node.create_publisher(Joy, 'joy', 10)
        self.wait(lambda: self.joy.get_subscription_count() and self.node.count_publishers('cmd_vel')
                  and self.node.count_publishers('grasp_hexapod/hold_motion'))
        self.spin(.4)
        self.twists.clear()
        self.holds.clear()

    def sample(self, button=None, axes=None):
        buttons = [0] * max(5, (button or 0) + 1)
        if button is not None:
            buttons[button] = 1
        msg = Joy(axes=axes if axes is not None else [0.] * 4, buttons=buttons)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        return msg

    def send(self, button=None, axes=None):
        msg = self.sample(button, axes)
        self.joy.publish(msg)
        self.spin(.04)
        return msg

    def stream(self, duration, button=None):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.send(button)

    def finish(self):
        self.pause = False
        for f in self.pending:
            f.set_result(True)
        self.pending.clear()
        self.spin(.08)

    def test_edges_and_disconnect(self):
        self.send()
        for _ in range(3):
            self.send(1, [-.3, .4, 0., -.5, 0., 0., 1.])
        self.wait(lambda: self.modes and self.grips and self.twists)
        self.assertEqual(self.modes, ['home'])
        self.assertEqual(self.grips, ['open'])
        self.assertAlmostEqual(self.twists[-1].linear.x, .08)
        self.assertAlmostEqual(self.twists[-1].linear.y, .06)
        self.assertAlmostEqual(self.twists[-1].angular.z, -.4775)
        self.fail = True
        self.send(4, [0.] * 6 + [-1.])
        self.stream(.4)
        self.assertEqual(self.modes, ['home', 'spin_search'])
        self.assertEqual(self.grips, ['open', 'clamp'])
        self.spin(.4)
        self.assertEqual(self.twists[-1], Twist())
        count = len(self.twists)
        self.spin(.2)
        self.assertEqual(len(self.twists), count)
        self.assertEqual(self.holds, [])

    def test_bad_frames_require_neutral(self):
        self.send(0)
        self.send(4, [0.] * 6 + [1.])
        self.assertFalse(self.modes or self.grips)
        for error in ('zero', 'expired', 'future', 'duplicate', 'axes', 'buttons', 'nan',
                      'axis_range', 'button_range', 'nanosec'):
            with self.subTest(error=error):
                self.send()
                prev = self.send(axes=[.3, 0., 0., 0.])
                self.assertNotEqual(self.twists[-1], Twist())
                msg = self.sample(0)
                now = self.node.get_clock().now().nanoseconds
                if error == 'duplicate':
                    msg.header.stamp = prev.header.stamp
                elif error in ('zero', 'expired', 'future'):
                    stamp = {'zero': 0, 'expired': now - 300_000_000, 'future': now + 30_000_000}
                    msg.header.stamp = Time(nanoseconds=stamp[error]).to_msg()
                elif error == 'nanosec':
                    msg.header.stamp.nanosec = 1_000_000_000
                elif error == 'axes':
                    msg.axes = [0.] * 3
                elif error == 'buttons':
                    msg.buttons = [1, 0, 0, 0]
                elif error == 'nan':
                    msg.axes[0] = float('nan')
                elif error == 'axis_range':
                    msg.axes[0] = 1.01
                else:
                    msg.buttons[0] = 2
                self.joy.publish(msg)
                self.spin(.05)
                self.assertEqual(self.twists[-1], Twist())
                count = len(self.twists)
                self.send(0)
                self.assertEqual(len(self.twists), count)
                self.assertFalse(self.modes or self.holds)
        self.send()
        self.send(0)
        self.assertEqual(self.modes, ['walk'])

    def test_late_success_and_recovery(self):
        self.send()
        self.pause = True
        self.send(4)
        self.wait(lambda: len(self.pending) == 1)
        self.spin(.65)
        self.assertEqual(self.holds, ['ABORT'])
        self.assertEqual(self.twists[-1], Twist())
        self.send(4)
        self.assertEqual(self.modes, ['spin_search'])
        self.send()
        self.finish()
        self.stream(.25)
        self.assertEqual(self.modes, ['spin_search'])
        self.assertEqual(self.holds, ['ABORT'])
        self.send(4)
        self.stream(.3)
        self.assertEqual(self.modes, ['spin_search', 'spin_search', 'approach'])
        self.spin(.3)
        self.assertEqual(self.holds, ['ABORT'])

    def test_semantic_takeover(self):
        self.send()
        self.pause = True
        self.send(4)
        self.wait(lambda: len(self.pending) == 1)
        semantic = self.node.create_publisher(RemoteCmd, 'grasp_hexapod/remote_cmd', 10)
        self.stream(.4)
        semantic.publish(RemoteCmd(mode='idle'))
        self.assertEqual(self.holds, ['ABORT'])
        count = len(self.twists)
        self.send(1)
        self.finish()
        self.assertEqual(len(self.twists), count)
        self.node.destroy_publisher(semantic)
        self.spin(.35)
        self.send(1)
        self.assertEqual(self.modes, ['spin_search'])
        self.send()
        self.send(1)
        self.assertEqual(self.modes, ['spin_search', 'home'])

    def test_pending_requests_bounded_and_invalidated(self):
        self.pause = True
        for _ in range(6):
            self.send()
            self.send(0)
        self.assertEqual(self.modes, ['walk'] * 4)
        self.joy.publish(Joy())
        self.spin(.2)
        self.assertEqual(self.holds, ['ABORT'])
        self.finish()
        self.send()
        self.send(1)
        self.assertEqual(self.modes, ['walk'] * 4 + ['home'])

    def test_long_press(self):
        self.send()
        self.stream(2.3, 7)
        self.stream(.3)
        self.assertEqual(self.modes, ['home', 'spin_search', 'approach', 'climb', 'dock'])

    def test_hold_namespace(self):
        package = 'grasp_hexapod_bt_control'
        exe = Path(get_package_prefix(package)) / 'lib' / package / 'remote_control_node'
        for topic in ('/other/hold', 'cmd_vel'):
            proc = subprocess.run([str(exe), '--ros-args', '-r', '__ns:=/hexapod_sim/remap',
                                   '-r', 'grasp_hexapod/hold_motion:=' + topic],
                                  capture_output=True, timeout=8, text=True)
            self.assertNotEqual(proc.returncode, 0)
            self.assertRegex(proc.stderr, 'outside dedicated namespace|aliased control endpoint')
