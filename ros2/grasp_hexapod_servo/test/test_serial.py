"""Exercise the installed servo_node against two ephemeral Linux PTYs."""

import importlib.util
import math
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from grasp_hexapod_msgs.srv import GripperAct
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


path = Path(get_package_share_directory("grasp_hexapod_servo")) / "test/serial_fixture.py"
spec = importlib.util.spec_from_file_location("serial_fixture", path)
fixture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture)
Bus = fixture.Bus


def generate_test_description():
    left, right = Bus(), Bus()
    nodes = [Node(
        package='grasp_hexapod_servo', executable='servo_node', name='test_' + side,
        namespace='test_pty_boards', output='screen',
        parameters=[{'side': side, 'backend': 'serial', 'port': bus.port, **options}])
        for side, bus, options in [('left', left, {'enable_hardware': True}),
                                   ('right', right, {})]]
    return LaunchDescription(nodes + [launch_testing.actions.ReadyToTest()]), {
        'left': left, 'right': right}


class TestSerial(unittest.TestCase):
    def test_wire(self, left, right):
        for bus in [left, right]:
            bus.worker.start()
            self.addCleanup(bus.close)
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('serial_probe', namespace='/test_pty_boards')
        self.addCleanup(node.destroy_node)
        legs = ('lf', 'lm', 'lb', 'rf', 'rm', 'rb')
        pubs = {leg: node.create_publisher(Float64MultiArray, leg + '_des', 1) for leg in legs}
        frames = {leg: [] for leg in legs}
        for leg in legs:
            node.create_subscription(JointState, leg + '_pos', frames[leg].append, 10)
        client = node.create_client(GripperAct, 'grasp_hexapod/gripper_act')

        def wait_for(predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and not predicate():
                rclpy.spin_once(node, timeout_sec=0.05)
            self.assertTrue(predicate())

        wait_for(lambda: all(len(f) >= 5 for f in frames.values()) and
                 all(pub.get_subscription_count() for pub in pubs.values()), 15)
        self.assertEqual(left.writes + right.writes, [])
        for pub in pubs.values():
            pub.publish(Float64MultiArray(data=[1.0, 0.0, math.pi / 3, 0.0] + [0.0] * 6))
        wait_for(lambda: abs(frames['lf'][-1].position[1] - math.pi / 3) < 1e-8)
        count = len(frames['lf'])
        wait_for(lambda: len(frames['lf']) >= count + 6)
        self.assertEqual(right.writes, [])  # read-only even with valid targets
        self.assertEqual(left.writes[:9], [(i, 31, b'\x01') for i in range(1, 10)])
        self.assertEqual(left.writes[9:], [
            (i, 1, (750 if i % 3 == 2 else 500).to_bytes(2, 'little') + b'\x21\x00')
            for i in range(1, 10)])  # one batch, no stale repeats
        pubs['lm'].publish(Float64MultiArray(data=[0.0] * 10))
        wait_for(lambda: len(left.writes) >= 27)
        self.assertEqual(left.writes[18:], [(i, 31, b'\x00') for i in range(1, 10)])

        self.assertTrue(client.wait_for_service(timeout_sec=5))
        count = len(frames['lf'])
        future = client.call_async(GripperAct.Request(action='clamp'))
        wait_for(future.done)
        self.assertTrue(future.result().success)
        self.assertEqual(left.positions[99], 840)
        self.assertGreater(len(frames['lf']), count + 5)
        self.assertEqual(left.errors + right.errors, [])
