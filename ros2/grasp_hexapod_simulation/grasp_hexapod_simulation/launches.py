"""Use the installed unmodified robot description and private visualization topics."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .model import PKG, URDF, local_only, namespace


def simulation(executable):
    gazebo = executable == "gazebo_runner"
    mode = "gazebo" if gazebo else "isaac"

    def nodes(context):
        ns = namespace(LaunchConfiguration("namespace").perform(context))
        if context.launch_configurations.get("ros_remaps"):
            raise ValueError("simulation does not accept inherited topic remaps")
        params = ({"enable_commands": ParameterValue(LaunchConfiguration("enable_commands"),
                                                    value_type=bool)}
                  if gazebo else {"trace": ParameterValue(LaunchConfiguration("trace"),
                                                           value_type=str)})
        local = dict(context.environment)
        local_only(local)
        tf = [("/tf", "tf"), ("/tf_static", "tf_static")]
        config = Path(get_package_share_directory("grasp_hexapod_control")) / "rviz/preview.rviz"
        return [
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 namespace=ns, output="screen", env=local, remappings=tf,
                 parameters=[{"robot_description": ParameterValue(URDF.read_text(), value_type=str),
                              "publish_frequency": 30.0}]),
            Node(package="rviz2", executable="rviz2", namespace=ns, env=local,
                 condition=IfCondition(LaunchConfiguration("rviz")), arguments=["-d", str(config)],
                 remappings=tf + [("/grasp_hexapod_preview/robot_description", "robot_description")]),
            Node(package=PKG, executable=executable, namespace=ns, output="screen",
                 parameters=[params], env=local, on_exit=[Shutdown()]),
        ]

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=f"hexapod_sim/{mode}"),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"]),
        (DeclareLaunchArgument("enable_commands", default_value="false", choices=["true", "false"])
         if gazebo else DeclareLaunchArgument("trace", description="Path to a 43-column servo trace CSV")),
        OpaqueFunction(function=nodes),
    ])
