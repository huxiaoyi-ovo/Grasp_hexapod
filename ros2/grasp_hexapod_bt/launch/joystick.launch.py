"""Semantic Joy bridge and BT. Use a separate controller with start_remote:=false."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="hexapod_sim"),
        DeclareLaunchArgument("enable_tasks", default_value="false"),
        DeclareLaunchArgument("remote_test", default_value="true"),
        DeclareLaunchArgument("start_remote", default_value="false", choices=["false"],
                              description="Direct remote_control_node is incompatible with this bridge."),
        Node(package="grasp_hexapod_bt", executable="remote_control", namespace=Arg("namespace"),
             output="screen"),
        Node(package="grasp_hexapod_bt", executable="run_real_bt", namespace=Arg("namespace"),
             parameters=[{key: ParameterValue(Arg(key), value_type=bool)
                          for key in ("enable_tasks", "remote_test")}], output="screen"),
    ])
