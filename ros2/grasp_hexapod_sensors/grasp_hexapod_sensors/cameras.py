"""Resolve optional camera drivers only after explicit hardware selection."""
from os import major, stat
from pathlib import Path
import re
from stat import S_ISCHR

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace, SetRemap


def dock_parameters(device):
    if not re.fullmatch(r"/dev/(?:video[0-9]+|cam_dock)", device):
        raise ValueError("specify video_device=/dev/videoN or /dev/cam_dock")
    # Follow the stable udev symlink, but reject a non-video character device.
    info = stat(device)
    if not S_ISCHR(info.st_mode) or major(info.st_rdev) != 81:
        raise ValueError("expected a V4L2 video device")
    control = Path(get_package_share_directory("grasp_hexapod_control"))
    calibration = (control / "config/dock_camera.yaml").resolve(strict=True)
    return dict(video_device=device, camera_name="dock_camera", frame_id="dock_camera_optical_frame",
                image_width=1280, image_height=720, framerate=10.0, io_method="mmap",
                pixel_format="yuyv2rgb", camera_info_url=calibration.as_uri())


def camera_actions(context):
    args = context.launch_configurations
    front, dock = args["start_front"] == "true", args["start_dock"] == "true"
    enabled = args["enable_hardware"] == "true"
    if not (front or dock or enabled):
        return []
    if not enabled or not (front or dock):
        raise ValueError("require enable_hardware and a selected camera")
    if args.get("ros_remaps"):
        raise ValueError("camera launch rejects inherited remaps")
    name = args["namespace"]
    if (not re.fullmatch(r"/?[A-Za-z_][A-Za-z_0-9]*(?:/[A-Za-z_][A-Za-z_0-9]*)*", name)
            or name.lstrip("/").split("/")[0] in ("hexapod_sim", "grasp_hexapod_preview")):
        raise ValueError("select a dedicated hardware namespace")
    ns = "/" + name.lstrip("/")
    actions = []
    if front:
        package = Path(get_package_share_directory("orbbec_camera"))
        launch = (package / "launch/gemini_330_series.launch.py").resolve(strict=True)
        params = dict(camera_name="camera", serial_number=args["serial_number"],
                      enable_color="true", color_width="848", color_height="480", color_fps="15",
                      enable_depth="true", depth_width="848", depth_height="480", depth_fps="15",
                      enable_frame_sync="true", depth_registration=args["depth_registration"],
                      enable_point_cloud="false", enable_colored_point_cloud="false",
                      enable_noise_removal_filter="false")
        # The included driver adds its own camera_name namespace.
        actions.append(GroupAction(scoped=True, forwarding=False, actions=[
            PushRosNamespace(ns),
            SetRemap(src="/tf", dst=ns + "/tf"),
            SetRemap(src="/tf_static", dst=ns + "/tf_static"),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
                                     launch_arguments=params.items()),
        ]))
    if dock:
        params = dock_parameters(args["video_device"])
        get_package_share_directory("usb_cam")
        actions.append(GroupAction(scoped=True, forwarding=False, actions=[
            Node(package="usb_cam", executable="usb_cam_node_exe", namespace=ns + "/dock_camera",
                 name="usb_cam", parameters=[params], output="screen"),
        ]))
    return actions


def description():
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("serial_number", default_value=""),
        DeclareLaunchArgument("video_device", default_value=""),
        *[DeclareLaunchArgument(key, default_value=default, choices=["true", "false"])
          for key, default in (("enable_hardware", "false"), ("start_front", "false"),
                               ("start_dock", "false"), ("depth_registration", "true"))],
        OpaqueFunction(function=camera_actions),
    ])
