from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, Image
from xiaolan_yolo_detection.msg import PerceptionStatus as Status, XiaolanDetection, XiaolanTarget


def generate_test_description():
    root = Path(get_package_share_directory('xiaolan_yolo_detection'))
    source = PythonLaunchDescriptionSource(str(root / 'launch' / 'xiaolan_yolo.launch.py'))
    return LaunchDescription([
        IncludeLaunchDescription(source, launch_arguments={
            'namespace': 'test_rgbd', 'detector': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestLocalization(unittest.TestCase):
    def test_valid_then_timeout(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('probe', namespace='/test_rgbd')
        self.addCleanup(node.destroy_node)
        boxes = node.create_publisher(XiaolanDetection, 'xiaolan/detection', 5)
        depth = node.create_publisher(Image, 'camera/depth/image_raw', 5)
        infos = [node.create_publisher(CameraInfo, f'camera/{name}/camera_info', 5)
                 for name in ('color', 'depth')]
        targets, states = [], []
        node.create_subscription(XiaolanTarget, 'xiaolan/target', targets.append, 10)
        node.create_subscription(Status, 'xiaolan/perception_status', states.append, 10)

        def wait_for(predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            self.assertTrue(predicate(), str(states[-1:]))
        wait_for(lambda: states and all(p.get_subscription_count() for p in infos + [depth, boxes]), 15)
        info = CameraInfo(width=80, height=60, k=[60., 0., 40., 0., 60., 30., 0., 0., 1.])
        info.header.frame_id = 'optical'
        image = Image(width=80, height=60, step=160, encoding='16UC1',
                      data=np.full((60, 80), 600, '<u2').tobytes())
        det = XiaolanDetection(detected=True, image_width=80, image_height=60, confidence=.9,
                               bbox_x=40, bbox_y=20, bbox_width=20, bbox_height=20,
                               center_u=50, center_v=30)
        for expected in (Status.TARGET_PENDING, Status.TARGET_VALID):
            info.header.stamp = node.get_clock().now().to_msg()
            image.header = det.header = info.header
            for publisher in infos:
                publisher.publish(info)
            depth.publish(image)
            boxes.publish(det)
            wait_for(lambda: states[-1].state == expected and targets and
                     targets[-1].header.stamp == info.header.stamp)
        self.assertTrue(targets[-1].detected)
        self.assertEqual(targets[-1].status, 'RIGHT')
        self.assertAlmostEqual(targets[-1].x_target, .1, places=5)
        self.assertAlmostEqual(targets[-1].z_target, .6, places=5)
        wait_for(lambda: states[-1].state == Status.FAULT and not targets[-1].detected)
        self.assertEqual(targets[-1].header.stamp, info.header.stamp)
