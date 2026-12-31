from pathlib import Path
import sys
import time

from grasp_hexapod_msgs.srv import GripperAct
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import pytest
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

sys.path.insert(0, str(Path(__file__).parent))
from support import ControllerTest


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        Node(package='grasp_hexapod_bt_control', executable='bt_control_node', namespace='loss',
             parameters=[{'gripper_timeout_s': .8}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestFault(ControllerTest):
    ns = 'loss'

    def test_gripper_pause_and_loss(self):
        positions = {}
        pubs = {}
        for leg in ('lb', 'lf', 'lm', 'rb', 'rf', 'rm'):
            positions[leg] = [0., 0., 0.]
            pubs[leg] = self.node.create_publisher(JointState, leg + '_pos', 1)
            self.node.create_subscription(Float64MultiArray, leg + '_des',
                                          lambda msg, leg=leg: positions.update({leg: msg.data[1:4]}), 1)

        def feedback():
            stamp = self.node.get_clock().now().to_msg()
            for leg, pub in pubs.items():
                msg = JointState()
                msg.header.stamp = stamp
                msg.name = [leg + '_' + j + '_joint' for j in ('thigh', 'knee', 'ankle')]
                msg.position = positions[leg]
                pub.publish(msg)

        def grip(req, res):
            self.assertEqual(req.action, 'open')
            if self.abort:
                self.hold.publish(String(data='ABORT opening'))
                time.sleep(.1)  # Reply after the scheduler has terminated the request.
            res.success = self.confirm
            res.message = 'opened' if self.confirm else 'readback failed'
            return res

        self.abort = self.confirm = False
        service = self.node.create_service(GripperAct, 'grasp_hexapod/gripper_act', grip)
        timer = self.node.create_timer(.03, feedback)
        self.spin(.5)
        self.assertIn('readback', self.result(self.call('home'), False))
        self.assertIn('home', self.result(self.call('release'), False))
        self.stopped()
        self.confirm = True
        count = len(self.targets)
        home = self.call('home')
        self.wait(lambda: len(self.targets) > count + 2)
        self.pausing = True
        self.wait(lambda: self.states[-1].status == 'paused')
        self.spin(5.4)
        self.assertFalse(home.done())
        self.pausing = False
        self.result(home, True)
        self.abort = True
        self.assertIn('ABORT', self.result(self.call('release'), False))
        self.stopped()
        self.assertEqual(self.states[-1].status, 'failed')
        self.abort = False
        self.assertIn('home', self.result(self.call('walk'), False))
        self.result(self.call('home'), True)
        self.confirm = False
        self.assertIn('readback', self.result(self.call('release'), False))
        self.assertIn('home', self.result(self.call('walk'), False))
        self.confirm = True
        self.result(self.call('home'), True)
        self.node.destroy_service(service)
        self.assertIn('timeout', self.result(self.call('release'), False))
        self.assertIn('home', self.result(self.call('walk'), False))
        self.stopped()
        self.node.create_service(GripperAct, 'grasp_hexapod/gripper_act', grip)
        self.result(self.call('home'), True)
        self.moving = True
        self.spin(.15)
        walk = self.call('walk')
        self.spin(.3)
        timer.cancel()
        self.assertIn('feedback', self.result(walk, False))
        timer.reset()
        self.stopped()
        self.assertIn('home', self.result(self.call('walk'), False))
