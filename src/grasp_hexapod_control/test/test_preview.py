"""Exercise the installed launch file in both default and demo modes."""

import math
from pathlib import Path
import time
import unittest
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from grasp_hexapod_msgs.msg import ModeStatus
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml


def generate_test_description():
    control = Path(get_package_share_directory('grasp_hexapod_control'))
    preview = PythonLaunchDescriptionSource(str(control / 'launch' / 'preview.launch.py'))
    return LaunchDescription([
        IncludeLaunchDescription(preview),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPreview(unittest.TestCase):
    def test_joint_stream(self, test_args):
        walk = test_args.get('demo_walk') == 'true'
        model = Path(get_package_share_directory('grasp_hexapod_description'))
        xml = (model / 'urdf' / 'grasp_hexapod.urdf').read_text()
        robot = ET.fromstring(xml)
        joints = robot.findall('joint')
        names = [f'{leg}_{joint}_joint'
                 for leg in ('lb', 'lf', 'lm', 'rb', 'rf', 'rm')
                 for joint in ('thigh', 'knee', 'ankle')]
        self.assertCountEqual(names, [joint.get('name') for joint in joints])
        config = yaml.safe_load((model / 'config' / 'joint_names_grasp_hexapod.yaml').read_text())
        self.assertCountEqual(names, filter(bool, config['controller_joint_names']))
        for mesh in robot.iter('mesh'):
            path = mesh.get('filename').removeprefix('package://grasp_hexapod_description/')
            self.assertTrue((model / path).is_file(), path)

        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('preview_probe', namespace='/grasp_hexapod_preview')
        self.addCleanup(node.destroy_node)
        samples, states, descriptions, transforms = [], [], [], set()
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(JointState, 'joint_states', samples.append, 10)
        node.create_subscription(ModeStatus, 'mode_status', states.append, 10)
        node.create_subscription(String, 'robot_description', descriptions.append, retained)
        node.create_subscription(TFMessage, 'tf', lambda msg: transforms.update(
            item.child_frame_id for item in msg.transforms), 10)

        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if len(samples) >= 25 and states and descriptions and len(transforms) >= 18:
                break
        self.assertGreaterEqual(len(samples), 25)
        self.assertTrue(states and descriptions)
        self.assertEqual(states[-1].mode, 'demo_walk' if walk else 'stand')
        self.assertEqual(descriptions[-1].data, xml)
        self.assertEqual(transforms, {j.find('child').get('link') for j in joints})
        topics = dict(node.get_topic_names_and_types())
        for topic in ('/tf', '/tf_static', '/joint_states', '/robot_description'):
            self.assertNotIn(topic, topics)

        for sample in samples:
            self.assertEqual(sample.name, names)
            self.assertEqual(len(sample.position), 18)
            self.assertTrue(all(math.isfinite(q) for q in sample.position))
        delta = max(abs(q - start) for sample in samples
                    for q, start in zip(sample.position, samples[0].position))
        if walk:
            self.assertGreater(delta, 0.01)
        else:
            self.assertLess(delta, 1e-9)
            # Q_STAND has opposite thigh offsets on lb and lf.
            pose = dict(zip(names, samples[0].position))
            self.assertAlmostEqual(pose['lb_thigh_joint'], 0.1745363, places=6)
            self.assertAlmostEqual(pose['lf_thigh_joint'], -0.1745295, places=6)
