"""Local control with two mock servo boards and optional Joy routing."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    servo = Path(get_package_share_directory('grasp_hexapod_servo'))
    options = {'enable_sim_climb': False, 'enable_sim_dock': False, 'require_climb_monitor': False,
               'visual_guidance_enabled': True, 'tag_guidance_enabled': True, 'tag_guidance_id': 255,
               'walk_tracking_guard': True, 'walk_guard_rate_limit': 4.0,
               'walk_guard_envelope': 0.40, 'walk_guard_lag_frames': 4,
               'walk_guard_fault_error': 0.35, 'walk_guard_fault_frames': 6,
               'walk_guard_stall_window_frames': 30, 'walk_guard_stall_max_lag_frames': 10,
               'walk_guard_stall_min_motion': 0.20, 'walk_guard_stall_ratio': 0.25,
               'walk_knee_sag_comp': False, 'walk_knee_sag_ref_deg': 3.0, 'walk_knee_sag_gain': 0.5,
               'walk_phase_duration': 0.40, 'walk_transfer_duration': 1.0 / 30.0,
               'dock_timeout_s': 120., 'climb_timeout_s': 180., 'dock_image_is_rectified': False}
    params = {key: ParameterValue(Arg(key), value_type=type(value)) for key, value in options.items()}
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=str(value).lower()) for key, value in options.items()),
        DeclareLaunchArgument('namespace', default_value='hexapod_sim'),
        DeclareLaunchArgument('start_servo', default_value='true'),
        DeclareLaunchArgument('command_duration_ms', default_value='33'),
        DeclareLaunchArgument('servo_sync_to_targets', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_remote', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(servo / 'launch' / 'servo_two_boards.launch.py')),
            condition=IfCondition(Arg('start_servo')),
            launch_arguments={'namespace': Arg('namespace'), 'backend': 'mock',
                              'left_port': '', 'right_port': '', 'enable_hardware': 'false',
                              'command_duration_ms': Arg('command_duration_ms'),
                              'sync_to_targets': Arg('servo_sync_to_targets')}.items()),
        Node(package='grasp_hexapod_bt_control', executable='bt_control_node',
             namespace=Arg('namespace'), parameters=[params], output='screen'),
        Node(package='grasp_hexapod_bt_control', executable='remote_control_node',
             namespace=Arg('namespace'), condition=IfCondition(Arg('start_remote')), output='screen'),
    ])
