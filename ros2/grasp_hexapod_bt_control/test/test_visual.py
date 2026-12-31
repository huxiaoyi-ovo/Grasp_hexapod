import math
from pathlib import Path
import sys

import pytest
from std_msgs.msg import String
from xiaolan_yolo_detection.msg import PerceptionStatus, TagDetection, XiaolanTarget

sys.path.insert(0, str(Path(__file__).parent))
from support import ControllerTest, simulated


@pytest.mark.launch_test
def generate_test_description():
    return simulated('test_visual')


class TestVisual(ControllerTest):
    ns = 'test_visual'

    def test_sources_and_gates(self):
        targets = self.node.create_publisher(XiaolanTarget, 'xiaolan/target', 1)
        health = self.node.create_publisher(PerceptionStatus, 'xiaolan/perception_status', 1)
        tags = self.node.create_publisher(TagDetection, 'xiaolan/tag_detections', 1)
        self.result(self.call('home'), True)
        for mode in ('dock', 'climb'):
            self.assertIn('disabled', self.result(self.call(mode), False))
        target = XiaolanTarget(detected=True, x_target=0., z_target=.55)
        target.header.frame_id = 'camera_color_optical_frame'
        status = PerceptionStatus(state=PerceptionStatus.TARGET_VALID)
        tag = TagDetection(id=254)
        tag.pose.position.x = .0329
        tag.pose.position.z = .1504
        tag.pose.orientation.y = -math.sin(3.1227 / 2.)
        tag.pose.orientation.w = math.cos(3.1227 / 2.)
        stamp = self.node.get_clock().now().to_msg()
        fresh = False

        def stream():
            target.header.stamp = self.node.get_clock().now().to_msg() if fresh else stamp
            status.header = target.header
            status.rgb_stamp = status.depth_stamp = target.header.stamp
            tag.header = target.header
            targets.publish(target)
            health.publish(status)
            tags.publish(tag)

        self.node.create_timer(.04, stream)
        self.result(self.call('spin_search'), False)
        fresh = True
        self.result(self.call('spin_search'), True)
        stand = self.targets[-1]
        approach = self.call('approach')
        self.wait(lambda: max(abs(x - y) for x, y in zip(stand, self.targets[-1])) > .01)
        self.spin(.35)
        self.assertFalse(approach.done())
        self.assertFalse(any('approach:tag:' in s.message for s in self.states))
        tag.id = 255
        tag.pose.position.z = .25
        self.wait(lambda: self.states[-1].message.startswith('approach:tag:'))
        tag.id = 254
        self.wait(lambda: self.states[-1].message == 'approach:visual')
        tag.id = 255
        tag.pose.position.z = .1504
        self.assertIn('tag alignment', self.result(approach, True))
        target.header.frame_id = 'wrong_frame'
        self.result(self.call('spin_search'), False)
        target.header.frame_id = 'camera_color_optical_frame'
        approach = self.call('approach')
        self.spin(.22)
        self.hold.publish(String(data='ABORT approach'))
        self.assertIn('ABORT', self.result(approach, False))
        self.stopped()
