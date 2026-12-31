from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    options = {"enable_ntrip": False, "host": "", "port": 0, "mountpoint": "", "tls": True,
               "timeout_s": 5., "reconnect_s": 1., "gga_max_age_s": 1.}
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="hexapod_sim"),
        *(DeclareLaunchArgument(k, default_value=str(v).lower()) for k, v in options.items()),
        Node(package="grasp_hexapod_sensors", executable="ntrip_node", namespace=Arg("namespace"),
             output="screen", parameters=[{
                 k: ParameterValue(Arg(k), value_type=type(v)) for k, v in options.items()
             }]),
    ])
