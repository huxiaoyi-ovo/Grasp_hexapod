"""Start independent boards. Serial access and actuator writes are separate opt-ins."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def boards(context):
    backend = LaunchConfiguration('backend').perform(context)
    ports = [LaunchConfiguration(side + '_port').perform(context) for side in ('left', 'right')]
    if backend == 'serial' and (not all(ports) or ports[0] == ports[1]):
        raise ValueError('serial requires distinct explicit left_port and right_port')
    return [Node(
        package='grasp_hexapod_servo', executable='servo_node', name='servo_' + side + '_node',
        namespace=LaunchConfiguration('namespace'), output='screen',
        parameters=[{
            'side': side, 'backend': backend, 'port': ParameterValue(port, value_type=str),
            'enable_hardware': ParameterValue(LaunchConfiguration('enable_hardware'), value_type=bool),
            'sync_to_targets': ParameterValue(LaunchConfiguration('sync_to_targets'), value_type=bool),
            'command_duration_ms': ParameterValue(LaunchConfiguration('command_duration_ms'), value_type=int),
        }]) for side, port in zip(('left', 'right'), ports)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='hexapod_sim'),
        DeclareLaunchArgument('backend', default_value='mock', choices=['mock', 'serial']),
        DeclareLaunchArgument('left_port', default_value=''),
        DeclareLaunchArgument('right_port', default_value=''),
        DeclareLaunchArgument('enable_hardware', default_value='false'),
        DeclareLaunchArgument('sync_to_targets', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('command_duration_ms', default_value='33'),
        OpaqueFunction(function=boards),
    ])
