"""Use only default mock nodes, never an external serial port."""

from pathlib import Path
import subprocess
import time
import unittest

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from grasp_hexapod_msgs.srv import GripperAct
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


def generate_test_description():
    package = Path(get_package_share_directory('grasp_hexapod_servo'))
    source = PythonLaunchDescriptionSource(str(package / 'launch' / 'servo_two_boards.launch.py'))
    sync = PythonLaunchDescriptionSource(str(package / 'launch' / 'servo_two_boards.launch.py'))
    return LaunchDescription([
        GroupAction(actions=[IncludeLaunchDescription(source)]),
        GroupAction(actions=[IncludeLaunchDescription(sync, launch_arguments={
            'namespace': 'hexapod_sim/sync', 'sync_to_targets': 'true'}.items())]),
        launch_testing.actions.ReadyToTest()])


class TestBoards(unittest.TestCase):
    def test_feedback_commands_and_gripper(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('board_probe', namespace='/hexapod_sim')
        self.addCleanup(node.destroy_node)
        legs = ('lf', 'lm', 'lb', 'rf', 'rm', 'rb')
        frames = {leg: [] for leg in legs}
        pubs = {}
        for leg in legs:
            node.create_subscription(JointState, leg + '_pos', frames[leg].append, 10)
            pubs[leg] = node.create_publisher(Float64MultiArray, leg + '_des', 1)
        client = node.create_client(GripperAct, 'grasp_hexapod/gripper_act')

        def wait_for(check, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and not check():
                rclpy.spin_once(node, timeout_sec=0.05)
            self.assertTrue(check())

        wait_for(lambda: all(len(f) >= 10 for f in frames.values()) and
                 all(pub.get_subscription_count() for pub in pubs.values()), 15)
        initial = {}
        for leg, history in frames.items():
            msg = history[-1]
            self.assertEqual(msg.name, [leg + '_' + j + '_joint' for j in ('thigh', 'knee', 'ankle')])
            self.assertEqual(len(msg.position), 3)
            initial[leg] = list(msg.position)
        self.assertAlmostEqual(initial['lf'][0], -0.1745295, places=6)
        self.assertAlmostEqual(initial['rf'][0], 0.1745363, places=6)

        def command(leg, delta, power=1.0):
            q = initial[leg].copy()
            q[0] += delta
            pubs[leg].publish(Float64MultiArray(data=[power] + q + [0.0] * 6))

        def advance():
            count = len(frames['lf'])
            wait_for(lambda: len(frames['lf']) >= count + 6)

        command('lf', .01)
        command('lm', .01)
        advance()
        command('lb', .01)
        advance()
        for leg in legs[:3]:
            self.assertEqual(list(frames[leg][-1].position), initial[leg])
        for leg in legs:
            command(leg, .02, 0.0 if leg == 'rb' else 1.0)
        advance()
        for leg in legs:
            expected = initial[leg][0] + (.02 if leg.startswith('l') else 0)
            self.assertAlmostEqual(frames[leg][-1].position[0], expected)
        for leg in legs:
            command(leg, .03)
        wait_for(lambda: all(abs(frames[leg][-1].position[0] - initial[leg][0] - .03) < 1e-8
                             for leg in legs))

        self.assertTrue(client.wait_for_service(timeout_sec=5))
        for side in ('left', 'right'):
            services = dict(node.get_service_names_and_types_by_node(
                'servo_' + side + '_node', '/hexapod_sim'))
            self.assertEqual('/hexapod_sim/grasp_hexapod/gripper_act' in services, side == 'left')
        for action, success in [('invalid', False), ('clamp', True), ('open', True)]:
            future = client.call_async(GripperAct.Request(action=action))
            wait_for(future.done)
            self.assertEqual(future.result().success, success)

    def test_sync_rate_under_fast_targets_and_idle(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('sync_probe', namespace='/hexapod_sim/sync')
        self.addCleanup(node.destroy_node)
        history = []
        node.create_subscription(JointState, 'lf_pos', history.append, 100)
        pubs = [node.create_publisher(Float64MultiArray, leg + '_des', 1) for leg in ('lf', 'lm', 'lb')]

        def spin(seconds):
            until = time.monotonic() + seconds
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.01)

        def measure(label):
            history.clear()
            spin(1.5)
            stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in history]
            self.assertGreater(len(stamps), 20)
            hz = (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0])
            print(label, 'feedback Hz', hz, flush=True)
            self.assertLess(hz, 31.)
            self.assertTrue(all(abs(m.position[0] - .01) < 1e-8 for m in history))

        msg = Float64MultiArray(data=[1., .01] + [0.] * 8)

        def burst():
            for pub in pubs:
                pub.publish(msg)

        timer = node.create_timer(.005, burst)
        deadline = time.monotonic() + 10.
        while not history or abs(history[-1].position[0] - .01) >= 1e-8:
            self.assertLess(time.monotonic(), deadline)
            spin(.08)
        measure('sync, 200 Hz input')
        timer.cancel()
        spin(.6)
        measure('sync, idle fallback')

    def test_isolation_before_serial_open(self):
        package = 'grasp_hexapod_servo'
        exe = Path(get_package_prefix(package)) / 'lib' / package / 'servo_node'
        for backend in ('mock', 'serial'):
            for remap in ('lf_pos:=/outside/lf_pos', 'rb_des:=/outside/rb_des',
                          'lb_des:=lf_des', 'lf_pos:=rf_pos', 'grasp_hexapod/gripper_act:=/outside/grip'):
                cmd = [str(exe), '--ros-args', '-p', 'backend:=' + backend,
                       '-r', '__ns:=/boards', '-r', remap]
                result = subprocess.run(cmd, capture_output=True, text=True, timeout=8.)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('outside or aliased', result.stderr, remap)
        result = subprocess.run([str(exe), '--ros-args', '-p', 'backend:=serial'],
                                capture_output=True, text=True, timeout=8.)
        self.assertIn('non-simulation namespace', result.stderr)
