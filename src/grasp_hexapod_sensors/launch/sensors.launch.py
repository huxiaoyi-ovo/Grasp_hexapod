from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = "grasp_hexapod_sensors"
    options = {"namespace": "hexapod_sim", "enable_hardware": "false", "enable_rtcm": "false",
               "imu_model": "A9", "orientation_std_deg": "0.0", "start_health": "true"}
    nodes = [Node(package=package, executable="sensor_health_monitor", namespace=Arg("namespace"),
                  condition=IfCondition(Arg("start_health")), output="screen")]
    for device in ("encoder", "lora", "gps", "imu"):
        options["start_" + device] = "false"
        options[device + "_port"] = ""
        params = {"enable_hardware": ParameterValue(Arg("enable_hardware"), value_type=bool),
                  "port": ParameterValue(Arg(device + "_port"), value_type=str)}
        if device == "gps":
            params["enable_rtcm"] = ParameterValue(Arg("enable_rtcm"), value_type=bool)
        elif device == "imu":
            params["model"] = ParameterValue(Arg("imu_model"), value_type=str)
            params["orientation_std_deg"] = ParameterValue(Arg("orientation_std_deg"), value_type=float)
        nodes.append(Node(package=package, executable=device + "_node", namespace=Arg("namespace"),
                          condition=IfCondition(Arg("start_" + device)), parameters=[params],
                          output="screen"))
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in options.items()), *nodes])
