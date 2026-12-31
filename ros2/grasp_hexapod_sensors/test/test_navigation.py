"""ROS graph checks for freshness, coherent snapshots and degraded streams."""

import time

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, PolygonStamped
from sensor_msgs.msg import NavSatFix, Imu, CameraInfo, Image, JointState
from grasp_hexapod_msgs.msg import SensorHealthArray
from grasp_hexapod_sensors.common import (
    BASE, BOARD, BOUNDARY, FIX, IMU, XIAOLAN, CONFIG, covariance_ok, stamp_ns,
)
from grasp_hexapod_sensors.navigation_node import NavigationNode
from grasp_hexapod_sensors.sensor_health_monitor import (
    HEALTH, TOPICS, HealthMonitor, Stream, measurement_valid,
)


NS = "/hexapod_sim/navigation_probe"


def nav(**kwargs):
    return NavigationNode(namespace=NS, parameter_overrides=[Parameter("simulation", value=True)],
                          **kwargs)


@pytest.fixture(autouse=True)
def ros():
    rclpy.init(args=[])
    yield
    rclpy.shutdown()


def fix():
    msg = NavSatFix(latitude=30., longitude=118., altitude=10., position_covariance_type=2)
    msg.position_covariance = [.0004, 0., 0., 0., .0004, 0., 0., 0., .001]
    msg.status.status = 2
    return msg


def imu():
    msg = Imu()
    msg.orientation.w = 1.
    msg.orientation_covariance = [.001, 0., 0., 0., .001, 0., 0., 0., .001]
    return msg


def test_explicit_simulation_and_remap():
    with pytest.raises(ValueError, match="installation_calibrated"):
        NavigationNode()
    with pytest.raises(ValueError, match="simulation_only"):
        NavigationNode(namespace="/field", parameter_overrides=[
            Parameter("config", value=str(CONFIG / "navigation_sim.yaml"))])
    with pytest.raises(ValueError, match="hexapod_sim"):
        NavigationNode(namespace="/field", parameter_overrides=[Parameter("simulation", value=True)])
    for name in (IMU, FIX, XIAOLAN, BASE, BOARD, BOUNDARY):
        with pytest.raises(ValueError, match="outside"):
            nav(cli_args=["--ros-args", "-r", name + ":=/hexapod_sim/other/channel"])


@pytest.mark.parametrize("case", ["zero", "future", "reverse", "unknown", "nan", "negative",
                                  "high", "no_fix", "non_unit", "no_orientation", "future_imu",
                                  "bad_gyro", "high_imu", "stale", "skew"])
def test_rejection(case):
    node = nav()
    ns = node.get_clock().now().nanoseconds
    gps, board, attitude = fix(), fix(), imu()
    for msg in (gps, board, attitude):
        msg.header.stamp = Time(nanoseconds=ns).to_msg()
    if case == "zero":
        gps.header.stamp = Time().to_msg()
    elif case == "future":
        gps.header.stamp.sec += 1
    elif case == "reverse":
        node.receive(FIX, gps)
        gps.header.stamp = Time(nanoseconds=ns - 1).to_msg()
    elif case == "unknown":
        gps.position_covariance_type = 0
    elif case == "nan":
        board.latitude = float("nan")
    elif case == "negative":
        board.position_covariance[8] = -.01
    elif case == "high":
        gps.position_covariance[0] = .004
    elif case == "no_fix":
        board.status.status = 0
    elif case == "non_unit":
        attitude.orientation.w = 1.2
    elif case == "no_orientation":
        attitude.orientation_covariance = [0.] * 9
    elif case == "future_imu":
        attitude.header.stamp.sec += 2
    elif case == "bad_gyro":
        attitude.angular_velocity.y = float("nan")
    elif case == "high_imu":
        attitude.orientation_covariance[4] = .1
    elif case == "stale":
        for msg in (gps, board, attitude):
            msg.header.stamp.sec -= 1
    elif case == "skew":
        gps.header.stamp = Time(nanoseconds=ns - 250_000_000).to_msg()
    for topic, msg in ((FIX, gps), (XIAOLAN, board), (IMU, attitude)):
        node.receive(topic, msg)
    node.publish_snapshot()
    # Emitting a snapshot consumes pending frames.
    assert node.pending
    node.destroy_node()


def test_health_frequency_and_values():
    stream = Stream(IMU, dict(max_age=.2, min_freq=30.))
    msg = imu()
    for index in range(1, 21):
        ns = index * 100_000_000
        msg.header.stamp = Time(nanoseconds=ns).to_msg()
        stream.receive(msg, ns, index / 10.)
    assert "rate" in stream.snapshot(ns, 2., 2.).reason
    assert "stale" in stream.snapshot(ns, 3., 3.).reason
    stream.receive(msg, ns, 3.)
    assert "reversed" in stream.snapshot(ns, 3., 3.).reason
    assert not measurement_valid("lf_pos", JointState(position=[0., float("nan"), 0.]))
    assert not measurement_valid("fix", NavSatFix())
    assert not measurement_valid("dock_camera/image_raw", Image())
    assert not measurement_valid("dock_camera/camera_info", CameraInfo())


def test_navigation_and_health_graph():
    navigation, health = nav(), HealthMonitor(namespace=NS)
    probe = rclpy.create_node("probe", namespace=NS)
    executor = SingleThreadedExecutor()
    for node in (navigation, health, probe):
        executor.add_node(node)
    messages = {FIX: fix(), XIAOLAN: fix(), IMU: imu()}
    messages[XIAOLAN].longitude += .00001
    for topic in TOPICS["servo"]:
        names = [topic[:2] + "_" + j + "_joint" for j in ("thigh", "knee", "ankle")]
        messages[topic] = JointState(name=names, position=[0.] * 3)
    messages["dock_camera/image_raw"] = Image(width=1, height=1, step=1, encoding="mono8", data=[0])
    messages["dock_camera/camera_info"] = CameraInfo(width=1, height=1, k=[1., 0., 0., 0., 1., 0., 0., 0., 1.])
    pubs = {k: probe.create_publisher(type(msg), k, 2) for k, msg in messages.items()}
    frames = {key: [] for key in (BASE, BOARD, BOUNDARY, HEALTH, "diagnostics")}
    for name, cls in ((BASE, PoseStamped), (BOARD, PoseStamped), (BOUNDARY, PolygonStamped),
                      (HEALTH, SensorHealthArray), ("diagnostics", DiagnosticArray)):
        probe.create_subscription(cls, name, frames[name].append, 10)

    def wait(check, timeout=5.):
        deadline = time.monotonic() + timeout
        while not check():
            assert time.monotonic() < deadline, frames[HEALTH][-1:]
            executor.spin_once(timeout_sec=.005)

    def feed():
        ns = probe.get_clock().now().nanoseconds
        for key, msg in messages.items():
            msg.header.stamp = Time(nanoseconds=ns - (10_000_000 if key == FIX else 0)).to_msg()
            pubs[key].publish(msg)

    wait(lambda: all(pub.get_subscription_count() for pub in pubs.values()) and frames[HEALTH])
    assert not any(item.fresh for item in frames[HEALTH][-1].sensors)
    feed()
    wait(lambda: all(frames[k] for k in (BASE, BOARD, BOUNDARY)))
    for key in (BASE, BOARD, BOUNDARY):
        assert stamp_ns(frames[key][0]) == stamp_ns(messages[FIX])
        assert frames[key][0].header.frame_id == "pv_map"
    assert abs(frames[BASE][0].pose.position.x) < 1e-8
    assert .95 < frames[BOARD][0].pose.position.x < .98
    assert len(frames[BOUNDARY][0].polygon.points) == 4
    assert frames[BOUNDARY][0].polygon.points[0].x == -3.
    wait_until = time.monotonic() + .3
    wait(lambda: time.monotonic() >= wait_until)
    assert len(frames[BASE]) == 1
    probe.create_timer(.02, feed)
    wait(lambda: all(v.fresh for v in frames[HEALTH][-1].sensors))
    assert {s.name for s in frames[HEALTH][-1].sensors} == {"imu", "gps", "rtk", "servo", "mono"}
    assert frames["diagnostics"]
    del messages["rm_pos"]
    wait(lambda: any(not v.fresh and "rm_pos" in v.reason for v in frames[HEALTH][-1].sensors))
    del messages[IMU]
    wait(lambda: all(not v.fresh for v in frames[HEALTH][-1].sensors if v.name in ("imu", "rtk")))
    executor.shutdown()
    for node in (navigation, health, probe):
        node.destroy_node()


@pytest.mark.parametrize("encoding,size,ok", [("bgr8", 3, True), ("rgb8", 3, True),
                                               ("mono8", 1, True), ("rgba8", 4, False),
                                               ("bgra8", 4, False)])
def test_camera_matches_dock_decoder(encoding, size, ok):
    msg = Image(width=1, height=1, encoding=encoding, step=size, data=bytes(size))
    assert measurement_valid("dock_camera/image_raw", msg) == ok
    msg.width = 4097
    msg.step = size * msg.width
    msg.data = bytes(msg.step)
    assert not measurement_valid("dock_camera/image_raw", msg)


@pytest.mark.parametrize("case", ["SIGINT", "SIGTERM", "constructor", "callback"])
def test_sensor_cli_cooperative_shutdown(monkeypatch, case):
    import signal
    from types import SimpleNamespace
    from grasp_hexapod_runtime import runner
    from grasp_hexapod_sensors import common

    events = []
    saved = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}

    def init(signal_handler_options):
        assert signal_handler_options == runner.SignalHandlerOptions.NO
        events.append("init")

    def create():
        events.append("create")
        if case == "constructor":
            raise RuntimeError(case)
        return SimpleNamespace(context=object(), destroy_node=lambda: events.append("destroy"))

    def spin_once(timeout_sec):
        assert 0 < timeout_sec <= .05 and "spin" not in events
        events.append("spin")
        if case == "callback":
            raise RuntimeError(case)
        sig = getattr(signal, case)
        # Call the handler actually installed by run(), without sending an OS signal.
        signal.getsignal(sig)(sig, None)
        events.append("callback finished")

    monkeypatch.setattr(runner, "SingleThreadedExecutor", lambda context: SimpleNamespace(
        add_node=lambda node: True, remove_node=lambda node: None,
        spin_once=spin_once, shutdown=lambda: None))
    monkeypatch.setattr(runner, "rclpy", SimpleNamespace(
        init=init, ok=lambda: True,
        try_shutdown=lambda: events.append("shutdown")))
    if case.startswith("SIG"):
        common.run(create)
        assert events == ["init", "create", "spin", "callback finished", "destroy", "shutdown"]
    else:
        with pytest.raises(RuntimeError, match=case):
            common.run(create)
        assert events == (["init", "create", "shutdown"] if case == "constructor" else
                          ["init", "create", "spin", "destroy", "shutdown"])
    assert all(signal.getsignal(sig) == handler for sig, handler in saved.items())


def _original_covariance_ok(values):
    cov = np.asarray(values).reshape(3, 3)
    return (np.isfinite(cov).all() and (cov.diagonal() > 0.).all()
            and np.allclose(cov, cov.T, atol=1e-12, rtol=0.)
            and np.linalg.eigvalsh(cov).min() >= 0.)


def _compare_covariance(values):
    expected = _original_covariance_ok(values)
    actual = covariance_ok(values)
    assert type(actual) is type(expected)
    assert actual == expected, values


def test_covariance_exact_diagonal(monkeypatch):
    def unexpected(*args, **kwargs):
        pytest.fail("exact float64 diagonal should not require eigvalsh")

    examples = [fix().position_covariance, imu().orientation_covariance]
    for index in range(3):
        for value in (1., 0., -0., -1., np.nan, np.inf, -np.inf, np.nextafter(0., 1.)):
            cov = np.eye(3)
            cov[0, 2] = -0.
            cov[index, index] = value
            examples.append(cov)
    expected = [_original_covariance_ok(cov) for cov in examples]
    monkeypatch.setattr(np.linalg, "eigvalsh", unexpected)
    for cov, reference in zip(examples, expected):
        result = covariance_ok(cov)
        assert type(result) is type(reference) and result == reference


def test_covariance_only_exact_float64_bypasses_solver(monkeypatch):
    solver = np.linalg.eigvalsh
    called = []

    def track(matrix):
        called.append(matrix)
        return solver(matrix)

    monkeypatch.setattr(np.linalg, "eigvalsh", track)
    examples = [np.eye(3, dtype=dtype) for dtype in (np.float32, np.int64)]
    for row in range(3):
        for col in range(3):
            if row != col:
                e = np.eye(3)
                e[row, col] = np.nextafter(0., 1.)
                examples.append(e)
    for example in examples:
        called.clear()
        assert covariance_ok(example)
        assert len(called) == 1


def test_covariance_full_checks_preserved():
    tiny = np.array([[1e-16, 2e-16, 0.], [2e-16, 1e-16, 0.], [0., 0., 1e-16]])
    indefinite = np.array([[1., 2., 0.], [2., 1., 0.], [0., 0., 1.]])
    singular = np.array([[1., 1., 0.], [1., 1., 0.], [0., 0., 1.]])
    for example in (tiny, indefinite, singular):
        _compare_covariance(example)
    assert not covariance_ok(tiny) and not covariance_ok(indefinite)
    assert covariance_ok(singular)
    for off_diagonal in (1e-12, np.nextafter(1e-12, 1.), .2, np.nan, np.inf, -np.inf):
        asymmetric = np.eye(3)
        asymmetric[1, 2] = off_diagonal
        _compare_covariance(asymmetric)


def test_covariance_random_equivalence():
    rng = np.random.default_rng(8712)
    for _ in range(128):
        matrix = rng.normal(size=(3, 3))
        for cov in (matrix, matrix + matrix.T, matrix @ matrix.T,
                    np.diag(matrix.diagonal()), np.diag(np.abs(matrix.diagonal()))):
            _compare_covariance(cov)
