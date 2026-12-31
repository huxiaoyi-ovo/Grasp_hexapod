"""Show the shared controller's stand or walking pose without hardware."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    namespace = 'grasp_hexapod_preview'
    description = Path(get_package_share_directory('grasp_hexapod_description'))
    control = Path(get_package_share_directory('grasp_hexapod_control'))
    urdf = (description / 'urdf' / 'grasp_hexapod.urdf').read_text(encoding='utf-8')
    tf_topics = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    return LaunchDescription([
        DeclareLaunchArgument('demo_walk', default_value='false',
                              description='Run a fixed walking demo with ideal feedback'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Show the preview in RViz 2'),
        Node(
            package='grasp_hexapod_control', executable='preview_node',
            namespace=namespace, output='screen',
            parameters=[{'demo_walk': ParameterValue(
                LaunchConfiguration('demo_walk'), value_type=bool)}],
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=namespace, output='screen', remappings=tf_topics,
            parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                         'publish_frequency': 30.0}],
        ),
        Node(
            package='rviz2', executable='rviz2', namespace=namespace,
            condition=IfCondition(LaunchConfiguration('rviz')),
            remappings=tf_topics,
            arguments=['-d', str(control / 'rviz' / 'preview.rviz')],
        ),
    ])
