from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='hexapod_sim'),
        DeclareLaunchArgument('output_frame', default_value='base_link'),
        DeclareLaunchArgument('trust_model', default_value='false'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('device', default_value='cpu'),
        DeclareLaunchArgument('segmentation_backend', default_value='auto',
                              choices=['auto', 'tensorrt_native']),
        Node(package='hexapod_perception', executable='perception_node',
             namespace=Arg('namespace'), output='screen',
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
             parameters=[{
                 'output_frame': ParameterValue(Arg('output_frame'), value_type=str),
                 'trust_model': ParameterValue(Arg('trust_model'), value_type=bool),
                 'model_path': ParameterValue(Arg('model_path'), value_type=str),
                 'device': ParameterValue(Arg('device'), value_type=str),
                 'segmentation_backend': ParameterValue(Arg('segmentation_backend'), value_type=str),
             }]),
    ])
