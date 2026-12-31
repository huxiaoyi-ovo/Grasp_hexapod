from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    controls = ("enable_tasks", "remote_test")
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="hexapod_sim"),
        *(DeclareLaunchArgument(name, default_value="false") for name in (*controls, "monitor")),
        Node(package="grasp_hexapod_bt", executable="run_real_bt", namespace=Arg("namespace"),
             parameters=[{name: ParameterValue(Arg(name), value_type=bool) for name in controls}],
             output="screen"),
        Node(package="grasp_hexapod_bt", executable="bt_monitor", namespace=Arg("namespace"),
             condition=IfCondition(Arg("monitor")), output="screen"),
    ])
