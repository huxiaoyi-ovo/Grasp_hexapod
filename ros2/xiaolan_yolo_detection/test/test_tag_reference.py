import math
from pathlib import Path
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from xiaolan_yolo_detection.msg import TagDetection
import yaml

from xiaolan_ros.record_tag_reference import FRAME, TOPIC, reference, sample


def message(yaw=0.0):
    msg = TagDetection(id=255, reprojection_error_px=2.0)
    msg.header.frame_id = FRAME
    msg.header.stamp.sec = 1
    msg.pose.position.x = 0.03
    msg.pose.position.z = 0.18
    msg.pose.orientation.y = -math.sin(yaw / 2)
    msg.pose.orientation.w = math.cos(yaw / 2)
    return msg


def test_age_and_yaw():
    assert sample(message(0.8), 1_250_000_000, 0)[1] == pytest.approx((0.03, 0.18, 0.8))
    assert sample(message(), 1_250_000_001, 0) is None
    assert sample(message(), 999_999_999, 0) is None
    assert sample(message(), 10**9, 10**9) is None
    assert sample(message(), 10**9, 10**9 + 1) is None


@pytest.mark.parametrize("field,value", [
    ("id", 0), ("header.frame_id", "wrong"), ("header.stamp.sec", 0),
    ("header.stamp.nanosec", 10**9), ("reprojection_error_px", 2.01),
    ("reprojection_error_px", -0.1), ("reprojection_error_px", float("nan")),
    ("pose.position.x", float("inf")), ("pose.position.y", float("nan")), ("pose.position.z", 0.0),
    ("pose.position.z", -0.5), ("pose.orientation.w", 0.0), ("pose.orientation.x", float("nan")),
    ("pose.orientation.z", 1.0),
])
def test_invalid_detection(field, value):
    msg = message()
    obj = msg
    *parents, name = field.split(".")
    for key in parents:
        obj = getattr(obj, key)
    setattr(obj, name, value)
    assert sample(msg, 10**9, 0) is None


def test_wrap_and_sample_std():
    samples = [sample(message(a), 10**9, 0)[1] for a in (math.pi - 0.01, -math.pi + 0.01)]
    (x, z, yaw), spread = reference(samples, 0.05, 0.01)
    assert (x, z, abs(yaw)) == pytest.approx((0.03, 0.13, math.pi))
    assert spread == pytest.approx((0.0, 0.0, math.sqrt(2) * 0.01))


@pytest.mark.parametrize("offset,overshoot", [(0.0, -0.1), (-0.1, 0.0), (0.17, 0.01),
                                             (0.19, 0.0), (float("nan"), 0.0), (0., float("inf"))])
def test_bad_distance(offset, overshoot):
    with pytest.raises(ValueError):
        reference([(0.0, 0.18, 0.0)], offset, overshoot)


def executable():
    pkg = "xiaolan_yolo_detection"
    return str(Path(get_package_prefix(pkg)) / "lib" / pkg / "record_tag_reference")


def test_installed_timeout():
    result = subprocess.run([executable(), "--ros-args", "-p", "timeout_s:=0.15",
                             "-r", "__ns:=/hexapod_sim/empty_" + uuid.uuid4().hex],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode != 0 and "0/30 fresh detections" in result.stderr
    assert "tag_ref_x_m" not in result.stdout


def test_installed_sample():
    ns = "/hexapod_sim/tag_" + uuid.uuid4().hex
    rclpy.init(args=[])
    node = rclpy.create_node("probe", namespace=ns)
    pub = node.create_publisher(TagDetection, TOPIC, 10)
    process = subprocess.Popen([executable(), "--ros-args", "-r", "__ns:=" + ns,
                                "-p", "timeout_s:=8.0", "-p", "offset_from_p0_m:=0.05"],
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        deadline = time.monotonic() + 10
        while process.poll() is None and time.monotonic() < deadline:
            msg = message(0.25)
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.02)
        out, err = process.communicate(timeout=2)
        assert process.returncode == 0, err
        assert "# 30 samples of tag 255" in out
        assert yaml.safe_load(out) == {"tag_ref_x_m": 0.03, "tag_p0_z_m": 0.13, "tag_ref_yaw_rad": 0.25}
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
