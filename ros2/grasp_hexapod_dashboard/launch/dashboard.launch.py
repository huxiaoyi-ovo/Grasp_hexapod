"""One loopback-only dashboard, optionally attached to a new simulated demo."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from grasp_hexapod_bringup.common import SHARE, local_environment, namespace


def start(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    ns = namespace(arg("namespace"))
    actions = []
    if arg("start_demo") == "true":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(SHARE / "launch/demo.launch.py")),
            launch_arguments={"namespace": ns, "local_shm": arg("local_shm"),
                              "enable_tasks": arg("enable_controls"), "remote_test": arg("remote_test"),
                              "start_sequence": "false"}.items()))
    actions.append(Node(package="grasp_hexapod_dashboard", executable="bt_dashboard",
                        namespace=ns, output="screen",
                        additional_env=local_environment(arg("local_shm") == "true"),
                        parameters=[{"enable_controls": arg("enable_controls") == "true",
                                     "port": int(arg("port"))}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="hexapod_sim"),
        DeclareLaunchArgument("port", default_value="8080"),
        *(DeclareLaunchArgument(key, default_value="true" if key == "local_shm" else "false",
                                choices=["false", "true"])
          for key in ("local_shm", "start_demo", "enable_controls", "remote_test")),
        OpaqueFunction(function=start),
    ])
