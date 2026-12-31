"""Exercise synchronized external mask, RGB-D and TF with no camera or weights."""

import json
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def generate_test_description():
    root = Path(get_package_share_directory('hexapod_perception'))
    source = PythonLaunchDescriptionSource(str(root / 'launch' / 'perception.launch.py'))
    return LaunchDescription([
        IncludeLaunchDescription(source, launch_arguments={'namespace': 'test_pose'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPerception(unittest.TestCase):
    def test_external_masks(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('probe', namespace='/test_pose')
        self.addCleanup(node.destroy_node)
        color = node.create_publisher(Image, 'camera/color/image_raw', 5)
        depth = node.create_publisher(Image, 'camera/depth/image_raw', 5)
        info = node.create_publisher(CameraInfo, 'camera/color/camera_info', 5)
        masks = node.create_publisher(Image, 'hexapod_perception/mask', 5)
        tf = node.create_publisher(TFMessage, 'tf_static',
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        board, position, poses, status = [], [], [], []
        for msg, name, data in [(PoseStamped, 'board_pose', board),
                                (PointStamped, 'xiaolan_position', position),
                                (PoseStamped, 'xiaolan_pose', poses)]:
            node.create_subscription(msg, 'hexapod_perception/' + name, data.append, 10)
        node.create_subscription(String, 'hexapod_perception/status',
                                 lambda m: status.append(json.loads(m.data)), 10)

        def wait_for(predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            self.assertTrue(predicate(), str(status[-2:]))
        wait_for(lambda: all(p.get_subscription_count() for p in (color, depth, info, masks, tf)), 15)
        transform = TransformStamped(child_frame_id='optical')
        transform.header.frame_id = 'base_link'
        transform.transform.rotation.w = 1.
        transform.transform.translation.z = .125
        tf.publish(TFMessage(transforms=[transform]))
        wait_for(lambda: status)
        calib = CameraInfo(width=160, height=100, k=[100., 0., 80., 0., 100., 50., 0., 0., 1.])
        calib.header.frame_id = 'optical'
        rgb = Image(width=160, height=100, encoding='rgb8', step=480, data=bytes(48000))
        z = Image(width=160, height=100, encoding='32FC1', step=640,
                  data=np.full((100, 160), .5, '<f4').tobytes())
        mask = Image(width=160, height=100, encoding='mono8', step=160)
        bits = np.zeros((100, 160), np.uint8)
        bits[10:90, 5:70] = 1
        bits[25:75, 80:150] = 2

        def send():
            mask.data = bits.tobytes()
            calib.header.stamp = node.get_clock().now().to_msg()
            rgb.header = z.header = mask.header = calib.header
            info.publish(calib)
            masks.publish(mask)
            depth.publish(z)
            color.publish(rgb)

        send()
        wait_for(lambda: board and position and status[-1]['xiaolan_position_valid'])
        self.assertFalse(poses)
        self.assertFalse(status[-1]['xiaolan_yaw_valid'])
        self.assertAlmostEqual(position[-1].point.z, .625)
        self.assertEqual(board[-1].header.frame_id, 'base_link')
        bits[45:55, 135:145] |= 4
        send()
        wait_for(lambda: poses and status[-1].get('xiaolan_direction_source') == 'front_feature')
        self.assertEqual(poses[-1].header.stamp, calib.header.stamp)
        self.assertAlmostEqual(abs(poses[-1].pose.orientation.w), 1.)
        bits[:] = 255
        send()
        wait_for(lambda: status[-1].get('reason') == 'INVALID_MASK_CLASSES')
        self.assertFalse(status[-1]['xiaolan_valid'])
        wait_for(lambda: status[-1].get('reason') == 'RGBD_OR_MASK_TIMEOUT')
