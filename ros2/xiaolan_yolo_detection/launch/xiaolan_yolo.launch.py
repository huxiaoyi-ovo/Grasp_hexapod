"""Subscribe to ROS images. No camera device or driver is started."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def node(executable, condition, parameters):
        return Node(package='xiaolan_yolo_detection', executable=executable,
                    namespace=Arg('namespace'), output='screen',
                    remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                    condition=IfCondition(Arg(condition)), parameters=[parameters])

    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='hexapod_sim'),
        DeclareLaunchArgument('detector', default_value='true'),
        DeclareLaunchArgument('target', default_value='true'),
        DeclareLaunchArgument('tag', default_value='false'),
        DeclareLaunchArgument('tag_id', default_value='255'),
        DeclareLaunchArgument('tag_size_m', default_value='0.05'),
        DeclareLaunchArgument('sparse', default_value='false'),
        DeclareLaunchArgument('backend', default_value='cpu', choices=['cpu', 'cuda', 'tensorrt', 'tensorrt_native']),
        DeclareLaunchArgument('engine_cache_dir', default_value=''),
        node('xiaolan_yolo_node', 'detector', {
            'backend': ParameterValue(Arg('backend'), value_type=str),
            'engine_cache_dir': ParameterValue(Arg('engine_cache_dir'), value_type=str)}),
        node('xiaolan_target_3d_node', 'target', {
            'sparse': ParameterValue(Arg('sparse'), value_type=bool)}),
        node('xiaolan_tag_node', 'tag', {
            'tag_id': ParameterValue(Arg('tag_id'), value_type=int),
            'tag_size_m': ParameterValue(Arg('tag_size_m'), value_type=float)}),
    ])
