"""Check the installed scheduler's read-only gait settings without commanding motion."""
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing.actions
import pytest
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.srv import DescribeParameters, GetParameters, SetParameters
from rclpy.parameter import Parameter

sys.path.insert(0, str(Path(__file__).parent))
from support import RosTest

PKG = 'grasp_hexapod_bt_control'
NS = '/hexapod_sim/parameter_test'
DEFAULTS = dict(walk_tracking_guard=True, walk_guard_rate_limit=4.0, walk_guard_envelope=0.40,
                walk_guard_lag_frames=4, walk_guard_fault_error=0.35, walk_guard_fault_frames=6,
                walk_guard_stall_window_frames=30, walk_guard_stall_max_lag_frames=10,
                walk_guard_stall_min_motion=0.20, walk_guard_stall_ratio=0.25,
                walk_knee_sag_comp=False, walk_knee_sag_ref_deg=3.0, walk_knee_sag_gain=0.5,
                walk_phase_duration=0.40, walk_transfer_duration=1.0 / 30.0)
OVERRIDES = dict(walk_tracking_guard=False, walk_guard_rate_limit=8.0, walk_guard_envelope=4./30.,
                 walk_guard_lag_frames=10, walk_guard_fault_error=0.1, walk_guard_fault_frames=30,
                 walk_guard_stall_window_frames=5, walk_guard_stall_max_lag_frames=0,
                 walk_guard_stall_min_motion=1.0, walk_guard_stall_ratio=0.9,
                 walk_knee_sag_comp=True, walk_knee_sag_ref_deg=6.0, walk_knee_sag_gain=1.0,
                 walk_phase_duration=0.60, walk_transfer_duration=0.10)


@pytest.mark.launch_test
def generate_test_description():
    launch = Path(get_package_share_directory(PKG)) / 'launch/control_only.launch.py'
    args = {key: str(value).lower() for key, value in OVERRIDES.items()}
    args.update(namespace=NS, command_duration_ms='44', servo_sync_to_targets='true')
    return LaunchDescription([
        Node(package=PKG, executable='bt_control_node', namespace=NS + '/defaults'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)), launch_arguments=args.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestParameters(RosTest):
    ns = NS

    def request(self, prefix, name, srv, **kwargs):
        client = self.node.create_client(srv, prefix + '/' + name)
        self.wait(client.service_is_ready, 10.)
        future = client.call_async(srv.Request(**kwargs))
        self.wait(future.done)
        return future.result()

    def check(self, prefix, expected):
        result = self.request(prefix, 'get_parameters', GetParameters, names=list(expected))
        for key, value in zip(expected, result.values):
            actual = Parameter.from_parameter_msg(ParameterMsg(name=key, value=value)).value
            self.assertIs(type(actual), type(expected[key]), key)
            self.assertEqual(actual, expected[key], key)
        self.assertEqual(len(result.values), len(expected))

    def test_default_and_launch(self):
        self.check('defaults/bt_control_node', DEFAULTS)
        self.check('bt_control_node', OVERRIDES)
        for side in ('left', 'right'):
            self.check('servo_' + side + '_node',
                       dict(backend='mock', port='', enable_hardware=False,
                            sync_to_targets=True, command_duration_ms=44))
        desc = self.request('bt_control_node', 'describe_parameters', DescribeParameters,
                            names=list(DEFAULTS)).descriptors
        self.assertEqual([d.name for d in desc if d.read_only], list(DEFAULTS))
        update = [Parameter(name, value=value).to_parameter_msg() for name, value in DEFAULTS.items()]
        results = self.request('bt_control_node', 'set_parameters', SetParameters, parameters=update).results
        self.assertEqual(len(results), len(DEFAULTS))
        self.assertTrue(all(not result.successful for result in results))
        self.check('bt_control_node', OVERRIDES)

    def test_sim_climb_config_startup(self):
        exe = Path(get_package_prefix(PKG)) / 'lib' / PKG / 'bt_control_node'
        control = 'grasp_hexapod_control'
        installed = Path(get_package_share_directory(control)) / 'config'
        with TemporaryDirectory() as prefix:
            # Shadow only the child process's package lookup, never the installed files.
            share = Path(prefix) / 'share'
            marker = share / 'ament_index/resource_index/packages' / control
            marker.parent.mkdir(parents=True)
            marker.touch()
            config = share / control / 'config'
            config.mkdir(parents=True)
            for name in ('climb_compact.json', 'workspace_bounds.csv'):
                (config / name).symlink_to(installed / name)
            route = config / 'climb_front_v16_7.json'
            env = dict(os.environ, AMENT_PREFIX_PATH=prefix + os.pathsep + os.environ['AMENT_PREFIX_PATH'])
            cmd = [str(exe), '--ros-args', '-r', '__ns:=' + NS + '/route']
            for content, error in ((None, str(route)), ('{', 'compact climb config is not valid JSON')):
                with self.subTest(content=content):
                    if content is not None:
                        route.write_text(content)
                    proc = subprocess.run(cmd + ['-p', 'enable_sim_climb:=true'], env=env,
                                          capture_output=True, timeout=6., text=True)
                    self.assertEqual(proc.returncode, 1, proc.stderr)
                    self.assertIn(error, proc.stderr)
            with subprocess.Popen(cmd, env=env) as node:
                try:
                    self.check('route/bt_control_node', dict(enable_sim_climb=False))
                finally:
                    node.terminate()
                    node.wait(timeout=6.)

    def test_invalid_startup(self):
        exe = Path(get_package_prefix(PKG)) / 'lib' / PKG / 'bt_control_node'
        cases = [
            ('walk_guard_rate_limit:=0.0',), ('walk_guard_rate_limit:=8.001',),
            ('walk_guard_envelope:=0.13', 'walk_guard_fault_error:=0.1'),
            ('walk_guard_envelope:=1.1',), ('walk_guard_lag_frames:=0',),
            ('walk_guard_lag_frames:=11',), ('walk_guard_lag_frames:=4294967300',),
            ('walk_guard_fault_error:=0.4',), ('walk_guard_fault_error:=0.0',),
            ('walk_guard_fault_frames:=31',), ('walk_guard_fault_frames:=0',),
            ('walk_guard_stall_window_frames:=4', 'walk_guard_stall_max_lag_frames:=0'),
            ('walk_guard_stall_window_frames:=91',), ('walk_guard_stall_max_lag_frames:=-1',),
            ('walk_guard_stall_window_frames:=12', 'walk_guard_stall_max_lag_frames:=8'),
            ('walk_guard_stall_min_motion:=0.05',), ('walk_guard_stall_min_motion:=1.1',),
            ('walk_guard_stall_ratio:=1.0',), ('walk_guard_stall_ratio:=0.0',),
            ('walk_knee_sag_gain:=-0.01',), ('walk_knee_sag_gain:=1.1',),
            ('walk_knee_sag_ref_deg:=-0.1',), ('walk_knee_sag_ref_deg:=6.1',),
            ('walk_phase_duration:=0.29',), ('walk_phase_duration:=0.61',),
            ('walk_transfer_duration:=0.033',), ('walk_transfer_duration:=0.11',),
            ('walk_guard_rate_limit:=.inf',), ('walk_knee_sag_ref_deg:=.nan',),
            ('walk_tracking_guard:=1',), ('walk_guard_lag_frames:=4.0',),
        ]
        for args in cases:
            with self.subTest(args=args):
                cmd = [str(exe), '--ros-args', '-r', '__ns:=' + NS + '/invalid']
                for arg in args:
                    cmd.extend(['-p', arg])
                proc = subprocess.run(cmd, capture_output=True, timeout=6., text=True)
                self.assertNotEqual(proc.returncode, 0)
                self.assertIn('walk_', proc.stderr)
