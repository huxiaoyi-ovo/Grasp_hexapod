from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
from rclpy.subscription import Subscription
from std_msgs.msg import Float64MultiArray, String

sys.path.insert(0, str(Path(__file__).parent))
from support import ControllerTest


@pytest.mark.launch_test
def generate_test_description():
    path = Path(get_package_share_directory('grasp_hexapod_bt_control'))
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path / 'launch/control_only.launch.py')),
                                 launch_arguments={'namespace': 'dual_board'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestControl(ControllerTest):
    ns = 'dual_board'

    def test_dual_mock(self):
        self.assertIn('unknown', self.result(self.call('nonsense'), False))
        self.assertIn('home', self.result(self.call('walk'), False))
        self.assertIn('home', self.result(self.call('release'), False))
        self.assertEqual(self.targets, [])
        homes = [self.call('home') for _ in range(9)]
        self.assertIn('too many', self.result(homes[-1], False, 2.))
        for home in homes[:-1]:
            self.result(home, True)
        self.wait(lambda: self.states and self.states[-1].status == 'success')
        self.assertEqual(self.states[-1].run, 1)
        self.assertGreaterEqual(len(self.targets), 40)
        self.assertTrue(all(len(t) == 10 and t[0] == 1. for t in self.targets))
        stand = self.targets[-1]
        self.result(self.call('release'), True)
        self.moving = True
        self.spin(.15)
        walk = self.call('walk')
        self.wait(lambda: max(abs(x - y) for x, y in zip(stand, self.targets[-1])) > .01)
        source, received = [], []

        def observe(_msg, info):
            received.append(time.monotonic_ns())
            source.append(info.get("source_timestamp") if isinstance(info, dict)
                          else getattr(info, "source_timestamp", None))

        # Humble calls subscriptions with just the message. On Jazzy the
        # required second argument opts into receiving the RMW metadata.
        callback = observe if hasattr(Subscription, 'CallbackType') else lambda msg: observe(msg, None)
        timing = self.node.create_subscription(Float64MultiArray, 'rf_des', callback, 100)
        self.wait(lambda: len(received) >= 121, 6.)
        self.node.destroy_subscription(timing)
        # Never mix system and steady times on RMWs without source stamps.
        stamps = source if all(source) else received
        clock = 'source' if stamps is source else 'received'
        gaps = [(b - a) * 1e-6 for a, b in zip(stamps, stamps[1:])]
        hz = 1000 * len(gaps) / sum(gaps)
        print(f'walk rf_des {clock} {hz:.3f} Hz, min/max {min(gaps):.3f}/{max(gaps):.3f} ms, '
              f'gaps over 50 ms {sum(g > 50 for g in gaps)}', flush=True)
        self.assertGreaterEqual(hz, 29.)
        self.assertLessEqual(hz, 30.5)
        self.assertFalse(walk.done())
        self.pausing = True
        self.wait(lambda: self.states[-1].status == 'paused')
        self.spin(.12)
        count = len(self.targets)
        self.spin(.35)
        self.assertGreater(len(self.targets), count + 1)
        self.assertEqual(len(set(self.targets[count:])), 1)
        self.pausing = False
        self.wait(lambda: self.states[-1].status == 'running')
        self.wait(lambda: self.targets[-1] != self.targets[count])
        self.hold.publish(String(data='PAUSE'))
        self.wait(lambda: self.states[-1].status == 'paused')
        self.moving = False
        self.spin(.1)
        count = len(self.targets)
        self.spin(.6)
        self.assertFalse(walk.done())
        self.assertEqual(len(set(self.targets[count:])), 1)
        self.moving = True
        self.spin(.1)
        self.hold.publish(String(data='RESUME'))
        self.wait(lambda: self.states[-1].status == 'running')
        self.wait(lambda: self.targets[-1] != self.targets[count])
        self.hold.publish(String(data='ABORT test'))
        for _ in range(10):
            self.hold.publish(String(data='pause'))
        self.assertIn('ABORT', self.result(walk, False))
        self.stopped()
        self.assertEqual(self.states[-1].status, 'failed')
        walk = self.call('walk')
        self.spin(.3)
        self.moving = False
        self.assertIn('cmd_vel', self.result(walk, False))
        self.stopped()
        self.moving = True
        self.spin(.1)
        walk = self.call('walk')
        self.spin(.3)
        home = self.call('home')
        self.assertIn('preempted', self.result(walk, False))
        self.moving = False
        self.result(home, True)
        self.assertTrue(any(s.status == 'preempted' and s.mode == 'walk' for s in self.states))
        self.hold.publish(String(data='ABORT between modes'))
        self.stopped()
        self.assertIn('home', self.result(self.call('walk'), False))
