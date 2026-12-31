"""Exercise the installed simulation monitor through ROS, including its failure paths."""

from collections import deque
from pathlib import Path
import re
import signal
import subprocess
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, NavSatFix
from std_msgs.msg import Bool
import yaml

from grasp_hexapod_msgs.msg import SensorHealthArray
from grasp_hexapod_sensors.common import BASE, BOARD, BOUNDARY, CONFIG, FIX, IMU, stamp_ns
from grasp_hexapod_sensors.sensor_health_monitor import HEALTH, TOPICS, measurement_valid


PKG = "grasp_hexapod_sensors"
EXE = Path(get_package_prefix(PKG)) / "lib" / PKG / "sensor_health_monitor_native"
STEREO = "grasp_hexapod/stereo_ok"
RAW, INFO = TOPICS["mono"]


def command(*args, ns=None):
    namespace = ns or "/hexapod_sim/health_" + uuid4().hex
    return [str(EXE), "--ros-args", "-r", "__ns:=" + namespace, *args]


def rejected(cmd, reason):
    result = subprocess.run(cmd, text=True, capture_output=True, timeout=8)
    assert result.returncode == 1 and reason in result.stderr, (result, result.stderr)


@pytest.mark.parametrize("namespace", ["/", "/field", "/hexapod_simulator"])
def test_namespace(namespace):
    rejected(command(ns=namespace), "requires a /hexapod_sim namespace")


@pytest.mark.parametrize("rule", [IMU + ":=/real/imu", "fix:=lf_pos", RAW + ":=other",
                                  HEALTH + ":=/hexapod_sim/other/health", "diagnostics:=status"])
def test_remap(rule):
    rejected(command("-r", rule), "unexpected sensor topic remap")


def config_file(tmp_path, mutate):
    data = yaml.safe_load((CONFIG / "sensor_health.yaml").read_text())
    mutate(data["sensors"])
    path = tmp_path / "health.yaml"
    path.write_text(yaml.safe_dump(data))
    return "config:=" + str(path)


@pytest.mark.parametrize("mutate,reason", [
    (lambda s: s.pop("mono"), "required sensor"),
    (lambda s: s["rtk"].update(enabled=False), "required sensor"),
    (lambda s: s["servo"].pop("lm_pos"), "required stream"),
    (lambda s: s["gps"][FIX].update(enabled=False), "required stream"),
    (lambda s: s["imu"][IMU].update(max_age=0.), "invalid max_age"),
    (lambda s: s["imu"][IMU].update(max_age=float("inf")), "invalid max_age"),
    (lambda s: s["gps"][FIX].update(min_freq=-1.), "min_freq"),
    (lambda s: s["gps"][FIX].update(min_freq=float("nan")), "min_freq"),
    (lambda s: s["stereo"].update(enabled=True, **{STEREO: {"enabled": False}}), "required stream"),
])
def test_configuration(tmp_path, mutate, reason):
    rejected(command("-p", config_file(tmp_path, mutate)), reason)


def test_invalid_rate():
    rejected(command("-p", "publish_hz:=0.0"), "invalid publish_hz")


def frames():
    imu = Imu()
    imu.orientation.w = 1.
    imu.orientation_covariance = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    fix = NavSatFix(latitude=30., longitude=118., altitude=1., position_covariance_type=2)
    fix.status.status = 2
    fix.position_covariance = [1., .2, 0., .2, 1., 0., 0., 0., 1.]
    area = PolygonStamped()
    area.polygon.points = [Point32(), Point32(x=1.), Point32(y=1.)]
    result = {IMU: imu, FIX: fix, BASE: PoseStamped(), BOARD: PoseStamped(), BOUNDARY: area,
              RAW: Image(width=1, height=2, step=4, encoding="bgr8", data=bytes(8)),
              INFO: CameraInfo(width=1, height=2, k=[1., 0., 0., 0., 1., 0., 0., 0., 1.]),
              STEREO: Bool(data=True)}
    for name in TOPICS["rtk"]:
        result[name].header.frame_id = "pv_map"
    for topic in (BASE, BOARD):
        result[topic].pose.orientation.w = 1.
    for topic in TOPICS["servo"]:
        names = [topic[:3] + joint + "_joint" for joint in ("ankle", "knee", "thigh")]
        result[topic] = JointState(name=names, position=[0.] * 3)
    assert all(measurement_valid(k, m) for k, m in result.items())
    return result


def check_report(report, diagnostics, groups):
    assert [s.name for s in report.sensors] == groups
    assert [s.name for s in diagnostics.status] == ["grasp_hexapod/" + g for g in groups]
    for sensor, status in zip(report.sensors, diagnostics.status):
        assert status.level == (DiagnosticStatus.OK if sensor.fresh else DiagnosticStatus.ERROR)
        assert status.message == (sensor.reason or "OK")
        assert sensor.fresh == (not sensor.reason)
        assert [v.key for v in status.values] == list(TOPICS[sensor.name])
        samples = []
        for v in status.values:
            match = re.fullmatch(r"(\d+\.\d{3}) s, (\d+\.\d) Hz", v.value)
            assert match, v
            samples.append(tuple(map(float, match.groups())))
        assert sensor.age_s == pytest.approx(max(a for a, _ in samples), abs=.00051)
        assert sensor.freq_hz == pytest.approx(min(f for _, f in samples), abs=.051)
    return {s.name: s for s in report.sensors}


@pytest.fixture
def probe(request, tmp_path):
    stereo = request.param
    args = []
    if stereo:
        cfg = config_file(tmp_path, lambda s: s["stereo"].update(enabled=True))
        args = ["-p", cfg, "-p", "publish_hz:=20.0"]
    ns = "/hexapod_sim/health_" + uuid4().hex
    rclpy.init(args=[])
    node = rclpy.create_node("probe", namespace=ns)
    process = subprocess.Popen(command(*args, ns=ns))
    try:
        reports, diagnostics = deque(maxlen=10), deque(maxlen=10)
        groups = [g for g in TOPICS if stereo or g != "stereo"]
        node.create_subscription(SensorHealthArray, HEALTH, lambda msg: reports.append(msg), 10)
        node.create_subscription(DiagnosticArray, "diagnostics", lambda msg: diagnostics.append(msg), 10)
        pub = {key: node.create_publisher(kind, key, qos_profile_sensor_data)
               for g in groups for key, kind in TOPICS[g].items()}

        def wait(predicate, messages=None, change_stamp=None, period=.012):
            deadline = time.monotonic() + 9.
            next_send = 0.
            while time.monotonic() < deadline:
                assert process.poll() is None
                if messages and time.monotonic() >= next_send:
                    stamp = node.get_clock().now().to_msg()
                    for key, msg in messages.items():
                        if key not in pub:
                            continue
                        if key != STEREO:
                            msg.header.stamp = stamp
                            if change_stamp:
                                change_stamp(key, msg)
                        pub[key].publish(msg)
                    next_send = time.monotonic() + period
                rclpy.spin_once(node, timeout_sec=.003)
                if reports and diagnostics and stamp_ns(reports[-1]) == stamp_ns(diagnostics[-1]):
                    values = check_report(reports[-1], diagnostics[-1], groups)
                    if predicate(values):
                        return values
            pytest.fail(str(reports[-1] if reports else "no health reports"))

        initial = wait(lambda _: all(p.get_subscription_count() for p in pub.values())
                       and ("sensor_health_monitor", ns) in node.get_node_names_and_namespaces())
        assert all(not s.online and not s.fresh and s.age_s == 999. and s.freq_hz == 0.
                   for s in initial.values())
        assert all(s.reason == "; ".join(k + " (no frames)" for k in TOPICS[s.name])
                   for s in initial.values())
        assert ("sensor_health_monitor", ns) in node.get_node_names_and_namespaces()
        yield wait
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
            node.destroy_node()
            rclpy.shutdown()
        assert process.returncode == 0


def healthy(groups):
    return all(s.fresh and s.online for s in groups.values())


@pytest.mark.parametrize("probe", [False], indirect=True)
def test_default_rates_timeout_and_recovery(probe):
    data = frames()
    probe(healthy, data)
    del data["rm_pos"]
    stalled = probe(lambda g: "rm_pos (stale or future stamp)" in g["servo"].reason, data)
    assert stalled["servo"].online and stalled["servo"].age_s > .5
    assert stalled["servo"].reason == "rm_pos (stale or future stamp)"
    data = frames()
    slow = probe(lambda g: " Hz below 30 Hz" in g["imu"].reason, data, period=.075)
    assert slow["imu"].online and not slow["imu"].fresh and slow["imu"].freq_hz < 30.
    probe(healthy, data)
    stopped = probe(lambda g: all("stale or future stamp" in s.reason for s in g.values()))
    assert all(s.online and not s.fresh for s in stopped.values())


@pytest.mark.parametrize("probe", [True], indirect=True)
def test_invalid_frames_and_stamps(probe):
    good = frames()
    probe(healthy, good)
    bad = frames()
    bad[IMU].orientation_covariance[1] = bad[IMU].orientation_covariance[3] = 2.
    bad[FIX].position_covariance[2] = 1e-10
    bad[BASE].pose.orientation.w = 1.1
    bad[BOARD].header.frame_id = "not_pv_map"
    bad[BOUNDARY].polygon.points[0].z = float("nan")
    bad["lb_pos"].name[0] = bad["lb_pos"].name[1]
    bad["rf_pos"].position[2] = float("inf")
    bad[RAW].step = 2**31 + 4  # A 32-bit height * step would wrap to the data length.
    bad[INFO].d = [float("nan")]
    bad[STEREO].data = False
    expected = {g: "; ".join(k + " (invalid data)" for k in topics
                             if not measurement_valid(k, bad[k])) for g, topics in TOPICS.items()}
    assert all(expected.values())
    probe(lambda g: all(s.online and not s.fresh and s.reason == expected[k] for k, s in g.items()), bad)
    probe(healthy, good)
    bad = frames()
    bad[BOUNDARY].polygon.points[2].y = 0.
    bad[IMU].angular_velocity.x = float("nan")
    bad[FIX].status.status = -1
    bad[RAW].encoding = "rgba8"
    probe(lambda g: all(g[k].reason == topic + " (invalid data)" for k, topic in
                        (("rtk", BOUNDARY), ("imu", IMU), ("gps", FIX), ("mono", RAW))), bad)
    probe(healthy, good)
    duplicate = good[IMU].header.stamp

    def corrupt(topic, msg):
        if topic == IMU:
            msg.header.stamp = duplicate
        elif topic == FIX:
            msg.header.stamp = type(duplicate)(sec=duplicate.sec - 1)
        elif topic == BASE:
            msg.header.stamp = type(duplicate)(sec=duplicate.sec + 1000)
        elif topic == BOARD:
            msg.header.stamp = type(duplicate)()
        elif topic == BOUNDARY:
            msg.header.stamp = type(duplicate)(sec=duplicate.sec, nanosec=1_000_000_000)

    reason = " (zero, reversed or future stamp)"
    probe(lambda g: all(g[k].reason == "; ".join(t + reason for t in TOPICS[k])
                        for k in ("rtk", "gps", "imu")), good, corrupt)
    probe(healthy, good)
