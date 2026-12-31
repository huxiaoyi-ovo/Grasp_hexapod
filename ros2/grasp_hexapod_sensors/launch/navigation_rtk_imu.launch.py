from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="hexapod_sim"),
        DeclareLaunchArgument("simulation", default_value="false"),
        DeclareLaunchArgument("config", default_value=""),
        Node(package="grasp_hexapod_sensors", executable="navigation_node",
             namespace=Arg("namespace"), output="screen", parameters=[{
                 "simulation": ParameterValue(Arg("simulation"), value_type=bool),
                 "config": ParameterValue(Arg("config"), value_type=str),
             }]),
    ])
