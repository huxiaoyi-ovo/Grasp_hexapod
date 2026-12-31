from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import PoseStamped
import pytest
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String

sys.path.insert(0, str(Path(__file__).parent))
from support import ControllerTest, simulated

NS = 'hexapod_sim/modes'


@pytest.mark.launch_test
def generate_test_description():
    return simulated(NS, enable_sim_climb='true', enable_sim_dock='true', dock_image_is_rectified='true')


class TestMission(ControllerTest):
    ns = NS

    def test_climb(self):
        refs = []
        self.node.create_subscription(PoseStamped, 'grasp_hexapod/sim/climb_reference', refs.append, 10)
        self.result(self.call('home'), True)
        climb = self.call('climb')
        self.wait(lambda: refs or climb.done(), 15.)
        self.assertTrue(refs, str(self.states[-3:]))
        self.assertEqual(refs[0].header.frame_id, 'climb_start')
        self.assertTrue(any(s.message == 'climb:prep' for s in self.states))
        self.wait(lambda: len(refs) >= 12 or climb.done())
        self.assertFalse(climb.done(), str(self.states[-3:]))
        self.pausing = True
        self.wait(lambda: self.states[-1].status == 'paused')
        self.spin(.2)
        count = len(refs)
        self.spin(.25)
        self.assertEqual(len(refs), count)
        self.pausing = False
        self.wait(lambda: len(refs) > count + 3 or climb.done())
        self.assertGreater(len(refs), count + 3)
        self.result(climb, True, 170.)
        self.assertGreater(len(refs), 100)

    def test_climb_reentry(self):
        refs = []
        topic = 'grasp_hexapod/sim/climb_reference'
        self.node.create_subscription(PoseStamped, topic, refs.append, 10)
        self.wait(lambda: self.node.count_publishers(topic) > 0)
        self.result(self.call('home'), True)

        def enter():
            start = len(self.states)
            refs.clear()
            future = self.call('climb')
            self.wait(lambda: refs or future.done(), 15.)
            self.assertTrue(refs, str(self.states[-3:]))
            prep = [s for s in self.states[start:] if s.mode == 'climb' and s.message == 'climb:prep']
            self.assertTrue(prep, str(self.states[-3:]))
            self.assertEqual(prep[0].status, 'running')
            self.assertEqual(refs[0].header.frame_id, 'climb_start')
            pose = refs[0].pose
            for value in (pose.position.x, pose.position.y, pose.position.z,
                          pose.orientation.x, pose.orientation.y, pose.orientation.z):
                self.assertAlmostEqual(value, 0.)
            self.assertAlmostEqual(abs(pose.orientation.w), 1.)
            self.wait(lambda: len(refs) >= 12 or future.done())
            self.assertFalse(future.done(), str(self.states[-3:]))
            return future, prep[0].run

        first, first_run = enter()
        home = self.call('home')
        self.assertIn('preempted by home', self.result(first, False))
        self.result(home, True)
        second, second_run = enter()
        self.assertGreater(second_run, first_run)

        def abort(future):
            self.hold.publish(String(data='ABORT reentry'))
            self.assertIn('ABORT reentry', self.result(future, False))
            self.assertIn('home', self.result(self.call('climb'), False))
            self.result(self.call('home'), True)

        abort(second)
        third, third_run = enter()
        self.assertGreater(third_run, second_run)
        abort(third)

    def test_dock(self):
        self.result(self.call('home'), True)
        path = Path(get_package_share_directory('grasp_hexapod_control')) / 'fixtures/full.png'
        gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        h, w = gray.shape
        image = Image(height=h, width=w, step=w, encoding='mono8', data=gray.tobytes())
        image.header.frame_id = 'dock_optical_frame'
        # Synthetic rectified projection centered on the archived ring fixture.
        cx, cy = 679.910188, 349.913702 + .065 / .182 * 360.625123
        info = CameraInfo(height=h, width=w, k=[500., 0., cx, 0., 500., cy, 0., 0., 1.])
        frames = self.node.create_publisher(Image, 'dock_camera/image_raw', 1)
        calibration = self.node.create_publisher(CameraInfo, 'dock_camera/camera_info', 1)
        lock = self.node.create_publisher(Bool, 'grasp_hexapod/dock/lock_confirmed', 1)

        def stream():
            image.header.stamp = self.node.get_clock().now().to_msg()
            info.header = image.header
            calibration.publish(info)
            frames.publish(image)

        self.node.create_timer(.09, stream)
        dock = self.call('dock')
        self.spin(.4)
        lock.publish(Bool(data=True))
        self.wait(lambda: self.states[-1].message == 'dock:aligned' or dock.done(), 50.)
        self.assertFalse(dock.done(), str(self.states[-4:]))
        self.spin(.35)
        self.assertFalse(dock.done())
        lock.publish(Bool(data=True))
        self.result(dock, True)
        self.assertTrue(any(s.message == 'dock:clamp' for s in self.states))
