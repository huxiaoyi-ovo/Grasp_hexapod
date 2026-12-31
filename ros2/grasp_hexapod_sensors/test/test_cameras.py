from os import makedev
from pathlib import Path
from stat import S_IFCHR
from types import SimpleNamespace
from unittest.mock import Mock

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace, SetRemap
import pytest

from grasp_hexapod_sensors import cameras


def evaluate(**options):
    path = Path(get_package_share_directory("grasp_hexapod_sensors")) / "launch/cameras.launch.py"
    context = LaunchContext()
    context.launch_configurations.update(options)
    description = PythonLaunchDescriptionSource(str(path)).get_launch_description(context)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            return action.execute(context)


@pytest.fixture(autouse=True)
def no_devices(monkeypatch):
    def fail(*args, **kwargs):
        pytest.fail("unexpected hardware or vendor lookup")
    for key in ("Node", "IncludeLaunchDescription", "stat", "get_package_share_directory"):
        monkeypatch.setattr(cameras, key, fail)


def test_default_launch():
    assert evaluate() == []


@pytest.mark.parametrize("options", [
    {"enable_hardware": "true"}, {"start_front": "true"}, {"start_dock": "true"},
    {"enable_hardware": "true", "start_front": "true", "namespace": "robot",
     "ros_remaps": [("/tf", "/outside")]},
])
def test_explicit_selection(options):
    with pytest.raises(ValueError):
        evaluate(**options)


@pytest.mark.parametrize("name", ["", "/", "/hexapod_sim", "hexapod_sim/r1", "/grasp_hexapod_preview",
                                  "grasp_hexapod_preview/test", "1robot", "/a//b", "a/../b"])
def test_bad_namespace(name):
    with pytest.raises(ValueError, match="namespace"):
        evaluate(enable_hardware="true", start_front="true", namespace=name)


@pytest.mark.parametrize("device", ["", "/dev/ttyUSB0", "/dev/cam_front", "/dev/video-1",
                                     "/dev/video0/../null", "video0"])
def test_bad_path(device):
    with pytest.raises(ValueError, match="video_device"):
        evaluate(enable_hardware="true", start_dock="true", namespace="robot", video_device=device)


def test_non_video_symlink(monkeypatch):
    monkeypatch.setattr(cameras, "stat", lambda _: SimpleNamespace(st_mode=S_IFCHR, st_rdev=makedev(1, 3)))
    with pytest.raises(ValueError, match="V4L2"):
        cameras.dock_parameters("/dev/cam_dock")


@pytest.mark.parametrize("registration", ["true", "false"])
def test_front(monkeypatch, tmp_path, registration):
    (tmp_path / "launch").mkdir()
    launch = tmp_path / "launch/gemini_330_series.launch.py"
    launch.touch()
    packages, include = Mock(return_value=str(tmp_path)), Mock()
    monkeypatch.setattr(cameras, "get_package_share_directory", packages)
    monkeypatch.setattr(cameras, "IncludeLaunchDescription", include)
    options = {} if registration == "true" else {"depth_registration": "false"}
    group, = evaluate(enable_hardware="true", start_front="true", namespace="robot/a",
                      serial_number="00123", **options)
    packages.assert_called_once_with("orbbec_camera")
    assert isinstance(group, GroupAction)
    context = LaunchContext()
    for action in group.get_sub_entities():
        if isinstance(action, (PushRosNamespace, SetRemap)):
            action.execute(context)
    assert context.launch_configurations["ros_namespace"] == "/robot/a"
    assert context.launch_configurations["ros_remaps"] == [
        ("/tf", "/robot/a/tf"), ("/tf_static", "/robot/a/tf_static")]
    params = dict(include.call_args.kwargs["launch_arguments"])
    assert params == dict(camera_name="camera", serial_number="00123", enable_color="true",
                          color_width="848", color_height="480", color_fps="15", enable_depth="true",
                          depth_width="848", depth_height="480", depth_fps="15", enable_frame_sync="true",
                          depth_registration=registration, enable_point_cloud="false",
                          enable_colored_point_cloud="false", enable_noise_removal_filter="false")


@pytest.mark.parametrize("device", ["/dev/video0", "/dev/cam_dock"])
def test_dock(monkeypatch, device):
    control = Path(get_package_share_directory("grasp_hexapod_control"))
    packages = Mock(side_effect={"usb_cam": "fake", "grasp_hexapod_control": str(control)}.__getitem__)
    driver = Mock()
    monkeypatch.setattr(cameras, "get_package_share_directory", packages)
    monkeypatch.setattr(cameras, "Node", driver)
    monkeypatch.setattr(cameras, "stat", lambda _: SimpleNamespace(st_mode=S_IFCHR, st_rdev=makedev(81, 0)))
    group, = evaluate(enable_hardware="true", start_dock="true", namespace="/robot", video_device=device)
    assert isinstance(group, GroupAction)
    args = driver.call_args.kwargs
    assert args["package"] == "usb_cam" and args["executable"] == "usb_cam_node_exe"
    assert args["namespace"] == "/robot/dock_camera"
    calibration = control / "config/dock_camera.yaml"
    assert args["parameters"] == [dict(
        video_device=device, camera_name="dock_camera", frame_id="dock_camera_optical_frame",
        image_width=1280, image_height=720, framerate=10.0, io_method="mmap",
        pixel_format="yuyv2rgb", camera_info_url=calibration.resolve(strict=True).as_uri())]
    assert isinstance(args["parameters"][0]["framerate"], float)
