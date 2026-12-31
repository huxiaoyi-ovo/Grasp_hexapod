"""Aggregate worst-stream health with ROS stamp and monotonic arrival checks."""

from collections import deque
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PolygonStamped, PoseStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, NavSatFix
from std_msgs.msg import Bool
from grasp_hexapod_msgs.msg import SensorHealth, SensorHealthArray

from .common import (BASE, BOARD, BOUNDARY, CONFIG, FIX, IMU, SensorNode, fix_valid, imu_valid,
                     load_config, positive, run, stamp_ns, unit_quaternion, xyz)

HEALTH = "grasp_hexapod/sensor_health"
TOPICS = {
    "imu": {IMU: Imu},
    "gps": {FIX: NavSatFix},
    "rtk": {BASE: PoseStamped, BOARD: PoseStamped, BOUNDARY: PolygonStamped},
    "servo": {leg + "_pos": JointState for leg in ("lb", "lf", "lm", "rb", "rf", "rm")},
    "mono": {"dock_camera/image_raw": Image, "dock_camera/camera_info": CameraInfo},
    "stereo": {"grasp_hexapod/stereo_ok": Bool},
}
WINDOW = 2.


def measurement_valid(topic, msg):
    if isinstance(msg, NavSatFix):
        return fix_valid(msg)
    if isinstance(msg, Imu):
        return imu_valid(msg)
    if isinstance(msg, JointState):
        names = {topic[:2] + "_" + j + "_joint" for j in ("thigh", "knee", "ankle")}
        return (len(msg.name) == len(msg.position) == 3 and set(msg.name) == names
                and all(math.isfinite(v) for v in msg.position))
    if isinstance(msg, PoseStamped):
        return (msg.header.frame_id == "pv_map" and unit_quaternion(msg.pose.orientation)
                and all(math.isfinite(v) for v in xyz(msg.pose.position)))
    if isinstance(msg, PolygonStamped):
        points = msg.polygon.points
        if (msg.header.frame_id != "pv_map" or not 3 <= len(points) <= 4096
                or not all(math.isfinite(v) for p in points for v in xyz(p))):
            return False
        return abs(sum(p.x * q.y - p.y * q.x for p, q in zip(points, points[1:] + points[:1]))) > 1e-6
    if isinstance(msg, CameraInfo):
        return (msg.width > 0 and msg.height > 0 and msg.k[0] > 0. and msg.k[4] > 0.
                and all(math.isfinite(v) for v in (*msg.k, *msg.d)))
    if isinstance(msg, Image):
        channels = {"mono8": 1, "rgb8": 3, "bgr8": 3}
        return (0 < msg.width <= 4096 and 0 < msg.height <= 4096 and msg.encoding in channels
                and msg.step >= msg.width * channels[msg.encoding]
                and len(msg.data) == msg.height * msg.step)
    return isinstance(msg, Bool) and msg.data


class Stream:
    def __init__(self, name, config):
        self.name = name
        self.max_age = positive(config["max_age"], "max_age")
        self.min_freq = config.get("min_freq", 0.)
        if self.min_freq < 0 or not math.isfinite(self.min_freq):
            raise ValueError("invalid min_freq")
        self.arrivals = deque()
        self.received = None
        self.stamp = 0
        self.error = "no frames"

    def receive(self, msg, now_ns, steady):
        # The optional stereo heartbeat has no Header.
        stamp = now_ns if isinstance(msg, Bool) else stamp_ns(msg)
        self.received = steady
        if stamp <= self.stamp or stamp > now_ns:
            self.error = "zero, reversed or future stamp"
            return
        self.stamp = stamp
        if not measurement_valid(self.name, msg):
            self.error = "invalid data"
            return
        self.error = ""
        self.arrivals.append(steady)
        self.trim(steady)

    def trim(self, steady):
        while self.arrivals and steady - self.arrivals[0] > WINDOW:
            self.arrivals.popleft()

    def snapshot(self, now_ns, steady, elapsed):
        self.trim(steady)
        age = 999. if not self.stamp else max((now_ns - self.stamp) * 1e-9, steady - self.received)
        freq = len(self.arrivals) / max(.001, min(elapsed, WINDOW))
        reason = self.error
        if not reason and (self.stamp > now_ns or age > self.max_age):
            reason = "stale or future stamp"
        if not reason and elapsed >= WINDOW and freq < self.min_freq:
            reason = f"rate {freq:.1f} Hz below {self.min_freq:g} Hz"
        return SensorHealth(name=self.name, online=self.received is not None, fresh=not reason,
                            age_s=age, freq_hz=freq, reason=reason)


class HealthMonitor(SensorNode):
    def __init__(self, **kwargs):
        super().__init__("sensor_health_monitor", **kwargs)
        settings = load_config(self.declare_parameter("config", str(CONFIG / "sensor_health.yaml")).value)
        self.streams = {}
        topics = [HEALTH, "diagnostics"]
        for sensor, mapping in TOPICS.items():
            group = settings["sensors"].get(sensor, {})
            if sensor == "stereo" and not group.get("enabled", False):
                continue
            if not group.get("enabled", True):
                raise ValueError("required sensor disabled: " + sensor)
            self.streams[sensor] = []
            for name in mapping:
                if name not in group or not group[name].get("enabled", True):
                    raise ValueError("missing required sensor stream: " + name)
                self.streams[sensor].append(Stream(name, group[name]))
                topics.append(name)
        self.check_topics(topics)
        for sensor, streams in self.streams.items():
            for stream in streams:
                self.create_subscription(TOPICS[sensor][stream.name], stream.name,
                                         lambda msg, s=stream: s.receive(
                                             msg, self.get_clock().now().nanoseconds, time.monotonic()),
                                         qos_profile_sensor_data)
        self.health = self.create_publisher(SensorHealthArray, HEALTH, 2)
        self.diagnostics = self.create_publisher(DiagnosticArray, "diagnostics", 2)
        self.started = time.monotonic()
        hz = positive(self.declare_parameter("publish_hz", 5.).value, "publish_hz")
        self.create_timer(1. / hz, self.publish_health, clock=self.steady)

    def publish_health(self):
        now = self.get_clock().now()
        steady = time.monotonic()
        report = SensorHealthArray()
        report.header.stamp = now.to_msg()
        diagnostics = DiagnosticArray(header=report.header)
        for name, streams in self.streams.items():
            parts = [s.snapshot(now.nanoseconds, steady, steady - self.started) for s in streams]
            reasons = [f"{p.name} ({p.reason})" for p in parts if p.reason]
            group = SensorHealth(name=name, online=all(p.online for p in parts),
                                 fresh=all(p.fresh for p in parts), age_s=max(p.age_s for p in parts),
                                 freq_hz=min(p.freq_hz for p in parts), reason="; ".join(reasons))
            report.sensors.append(group)
            diagnostics.status.append(DiagnosticStatus(
                level=DiagnosticStatus.OK if group.fresh else DiagnosticStatus.ERROR,
                name="grasp_hexapod/" + name, message=group.reason or "OK",
                values=[KeyValue(key=p.name, value=f"{p.age_s:.3f} s, {p.freq_hz:.1f} Hz") for p in parts]))
        self.health.publish(report)
        self.diagnostics.publish(diagnostics)


def main():
    run(HealthMonitor)
