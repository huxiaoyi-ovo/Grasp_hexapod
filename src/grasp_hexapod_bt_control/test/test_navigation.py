from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
import pytest
from std_msgs.msg import Bool

sys.path.insert(0, str(Path(__file__).parent))
from support import ControllerTest, simulated


@pytest.mark.launch_test
def generate_test_description():
    return simulated('hexapod_sim/navigation', visual_guidance_enabled='false',
                     enable_sim_climb='true', require_climb_monitor='true')


class TestNavigation(ControllerTest):
    ns = 'hexapod_sim/navigation'

    def test_navigation(self):
        self.result(self.call('home'), True)
        self.assertIn('RTK/IMU', self.result(self.call('climb'), False))
        self.result(self.call('home'), True)
        self.assertIn('requires visual', self.result(self.call('spin_search'), False))
        self.assertIn('pv_map', self.result(self.call('approach'), False))
        self.result(self.call('home'), True)
        prefix = 'grasp_hexapod/navigation/'
        base = self.node.create_publisher(PoseStamped, prefix + 'base_pose', 1)
        object_pose = self.node.create_publisher(PoseStamped, prefix + 'xiaolan_pose', 1)
        polygon = self.node.create_publisher(PolygonStamped, prefix + 'pv_boundary', 1)
        landing = self.node.create_publisher(Bool, 'grasp_hexapod/landing_confirmed', 1)
        pose = PoseStamped()
        pose.header.frame_id = 'pv_map'
        pose.pose.orientation.w = 1.
        boundary = PolygonStamped()
        boundary.polygon.points = [Point32(x=x, y=y) for x, y in
                                   [(-2., -2.), (2., -2.), (2., 2.), (-2., 2.)]]

        fault = None

        def stream():
            pose.header.stamp = self.node.get_clock().now().to_msg()
            pose.header.frame_id = 'invalid' if fault == 'xiaolan' else 'pv_map'
            pose.pose.position.x = pose.pose.position.y = pose.pose.position.z = 0.
            object_pose.publish(pose)
            # Original fixed left approach pose from the golden geometry test.
            pose.pose.position.x = -.55
            pose.pose.position.y = -.037694497636
            pose.pose.position.z = .0698846805
            pose.header.frame_id = 'invalid' if fault == 'base' else 'pv_map'
            base.publish(pose)
            pose.header.frame_id = 'pv_map'
            boundary.header = pose.header
            boundary.polygon.points[0].z = float('nan') if fault == 'boundary' else 0.
            polygon.publish(boundary)
            if publish_landing:
                landing.publish(Bool(data=True))

        publish_landing = True
        self.node.create_timer(.03, stream)
        self.spin(.4)
        publish_landing = False
        self.spin(.5)
        self.assertIn('landing', self.result(self.call('approach'), False))
        publish_landing = True
        self.result(self.call('home'), True)
        self.spin(.25)
        self.assertIn('navigation', self.result(self.call('approach'), True))

        # Before the pose cache expires, a newly invalid input must revoke it.
        for source in ('base', 'xiaolan', 'boundary'):
            with self.subTest(source=source):
                fault = source
                self.spin(.07)
                self.assertIn('pv_map', self.result(self.call('approach'), False))
                fault = None
                self.result(self.call('home'), True)
                self.assertIn('navigation', self.result(self.call('approach'), True))

    def test_sim_namespace(self):
        package = 'grasp_hexapod_bt_control'
        exe = Path(get_package_prefix(package)) / 'lib' / package / 'bt_control_node'
        for pair in ('__ns:=/outside', 'lf_des:=/outside/lf_des',
                     'lf_pos:=/hexapod_sim/other/lf_pos', 'cmd_vel:=/outside/cmd_vel',
                     'grasp_hexapod/hold_motion:=/outside/hold',
                     'grasp_hexapod/mode_status:=/outside/status',
                     'grasp_hexapod/imu:=/outside/imu',
                     'grasp_hexapod/dock/lock_confirmed:=/outside/lock',
                     'grasp_hexapod/sim/climb_reference:=/outside/reference',
                     'dock_camera/image_raw:=/outside/image', 'xiaolan/target:=/outside/target',
                     'grasp_hexapod/switch_mode:=/outside/switch',
                     'grasp_hexapod/gripper_act:=/outside/gripper'):
            cmd = [str(exe), '--ros-args', '-p', 'enable_sim_climb:=true', '-r']
            if not pair.startswith('__ns'):
                cmd.extend(['__ns:=/hexapod_sim/remap', '-r'])
            proc = subprocess.run(cmd + [pair], capture_output=True, timeout=8, text=True)
            self.assertNotEqual(proc.returncode, 0)
            expected = ('simulated climb reference may not be remapped' if 'climb_reference' in pair
                        else 'outside /hexapod_sim')
            self.assertIn(expected, proc.stderr, pair)

    def test_no_escape_without_climb(self):
        package = 'grasp_hexapod_bt_control'
        for executable, remaps in (
                ('bt_control_node', ['lf_des:=/other/lf_des', 'lf_pos:=/other/lf_pos',
                                     'grasp_hexapod/hold_motion:=/other/hold', 'lb_des:=lf_des']),
                ('remote_control_node', ['joy:=/other/joy', 'cmd_vel:=/other/cmd_vel',
                                         'grasp_hexapod/gripper_act:=/other/gripper',
                                         'grasp_hexapod/switch_mode:=/other/switch'])):
            exe = Path(get_package_prefix(package)) / 'lib' / package / executable
            for pair in remaps:
                cmd = [str(exe), '--ros-args', '-r', '__ns:=/hexapod_sim/remap', '-r', pair]
                proc = subprocess.run(cmd, capture_output=True, timeout=8, text=True)
                self.assertNotEqual(proc.returncode, 0)
                self.assertRegex(proc.stderr, 'outside dedicated namespace|aliased control endpoint')
