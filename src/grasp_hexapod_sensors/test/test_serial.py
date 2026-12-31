"""Installed executables over temporary, inherited pseudo-terminal pairs only."""

import math
import os
from pathlib import Path
import pty
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Vector3Stamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu, MagneticField, NavSatFix
from std_msgs.msg import Bool, Float64, Int32, String, UInt8MultiArray
from grasp_hexapod_msgs.msg import EncoderState
from grasp_hexapod_sensors.common import IMU
from grasp_hexapod_sensors.serial_nodes import ENCODER, LANDING, MAG, MAG_RAW, SerialNode, _ReadWatch
from test_protocols import ENC, GGA, GST, LORA, RTCM, imu_bytes

PACKAGE = "grasp_hexapod_sensors"


class Session:
    def __init__(self, device, **parameters):
        ns = "/hexapod_sim/pty_" + device + "_" + str(os.getpid())
        self.probe = rclpy.create_node("probe", namespace=ns)
        self.master, self.slave = pty.openpty()
        os.set_blocking(self.master, False)
        params = {"port": os.ttyname(self.slave), "test_pty_fd": self.master, **parameters}
        cmd = [str(Path(get_package_prefix(PACKAGE)) / "lib" / PACKAGE / (device + "_node")),
               "--ros-args", "-r", "__ns:=" + ns]
        for key, value in params.items():
            cmd.extend(["-p", f"{key}:={value}"])
        self.proc = subprocess.Popen(cmd, pass_fds=(self.master,))
        self.received = bytearray()

    def close(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
        self.proc.wait(timeout=6.)
        for fd in (self.master, self.slave):
            os.close(fd)
        self.probe.destroy_node()
        assert self.proc.returncode == 0

    def subscribe(self, msg_type, name):
        results = []
        self.probe.create_subscription(msg_type, name, results.append, 20)
        self.wait(lambda: self.probe.count_publishers(name))
        # Discovery is asynchronous on both ends. Allow the driver to match
        # this reader before injecting its one-shot serial frame.
        self.spin(.3)
        return results

    def wait(self, condition, timeout=8.):
        deadline = time.monotonic() + timeout
        while not condition():
            assert self.proc.poll() is None
            assert time.monotonic() < deadline
            rclpy.spin_once(self.probe, timeout_sec=.01)
            try:
                self.received.extend(os.read(self.master, 4096))
            except BlockingIOError:
                pass

    def spin(self, seconds=.15):
        deadline = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() > deadline)

    def send(self, data):
        assert os.write(self.master, data) == len(data)


@pytest.fixture
def start():
    rclpy.init(args=[])
    sessions = []

    def create(name, **kwargs):
        session = Session(name, **kwargs)
        sessions.append(session)
        return session

    yield create
    for session in sessions:
        session.close()
    rclpy.shutdown()


def test_encoder(start):
    h = start("encoder")
    samples = h.subscribe(EncoderState, ENCODER)
    landed = h.subscribe(Bool, LANDING)
    angles = h.subscribe(Float64, "encoder_angle")
    raw = h.subscribe(Int32, "encoder_raw")
    h.wait(lambda: bytes.fromhex("000300000002c5da") in h.received and samples)
    assert not samples[-1].landed and math.isnan(samples[-1].angle)
    h.send(b"noise" + ENC[:4])
    h.spin(.02)
    h.send(ENC[4:])
    h.wait(lambda: samples[-1].landed and raw and angles and landed and landed[-1].data)
    first = samples[-1].header.stamp
    assert raw[-1].data == 90063 and angles[-1].data == pytest.approx(123.68270874)
    h.send(ENC[:-1] + b"x")
    h.wait(lambda: not landed[-1].data and math.isnan(samples[-1].angle))
    assert samples[-1].header.stamp == first
    h.send(ENC)
    h.wait(lambda: samples[-1].landed)
    h.wait(lambda: not samples[-1].landed and math.isnan(samples[-1].angle))


@pytest.mark.parametrize("options", [{}, {"event_driven_read": False}])
def test_lora(start, options):
    h = start("lora", **options)
    commands = h.subscribe(String, "lora/command")
    pub = h.probe.create_publisher(String, "lora/status", 1)
    h.wait(pub.get_subscription_count)
    h.send(b"noise" + LORA[:-1] + b"9\r\n" + LORA[:4])
    h.spin(.05)
    assert not commands
    h.send(LORA[4:] + b"\r\n" + LORA + b"\r\n")
    h.wait(lambda: len(commands) == 2)
    assert commands[0].data == "CMD,HEX,RELEASE,NOW"
    pub.publish(String(data="STA,HEX,DONE,3.00,-2.00"))
    h.wait(lambda: b"STA,HEX,DONE,3.00,-2.00*51\r\n" in h.received)


@pytest.mark.parametrize("enabled", [False, True])
def test_gps_and_rtcm(start, enabled):
    h = start("gps", enable_rtcm=enabled, gst_max_age_s=.25)
    fixes = h.subscribe(NavSatFix, "fix")
    lines = h.subscribe(String, "nmea/gga")
    pub = h.probe.create_publisher(UInt8MultiArray, "nmea/rtcm", 10)
    h.wait(lambda: b"GPGGA 1\r\n" in h.received)
    h.send(GGA[:-1] + b"0\r\n" + GST + b"\r\n" + GGA[:20])
    h.spin(.04)
    assert not fixes and not lines
    h.send(GGA[20:] + b"\r\n")
    h.wait(lambda: fixes and lines)
    assert lines[0].data == GGA.decode()
    assert fixes[0].status.status == 2 and fixes[0].altitude == 10.
    assert fixes[0].position_covariance[::4] == pytest.approx([.0009, .0004, .0016])
    h.spin(.35)
    h.send(GGA + b"\r\n")
    h.wait(lambda: len(fixes) == 2)
    assert fixes[-1].position_covariance_type == 0
    if enabled:
        h.wait(pub.get_subscription_count)
    else:
        assert pub.get_subscription_count() == 0
    pub.publish(UInt8MultiArray(data=list(RTCM[:-1] + b"0")))
    h.spin()
    assert b"\xd3" not in h.received
    pub.publish(UInt8MultiArray(data=list(RTCM)))
    if enabled:
        h.wait(lambda: RTCM in h.received)
    else:
        h.spin()
        assert RTCM not in h.received


@pytest.mark.parametrize("model", ["A9", "B6", "B9", "TB100"])
def test_imu(start, model):
    h = start("imu", model=model, orientation_std_deg=0. if model == "B6" else 2.)
    samples = h.subscribe(Imu, IMU)
    fields = h.subscribe(MagneticField, MAG)
    raw = h.subscribe(Vector3Stamped, MAG_RAW)
    frame = imu_bytes(model)
    h.spin(.08)
    h.send(frame[:-1] + bytes([frame[-1] ^ 1]))
    h.spin(.03)
    assert not samples
    h.send(frame[:3])
    h.spin(.02)
    h.send(frame[3:] + frame)
    h.wait(lambda: len(samples) == 2)
    h.spin(.05)
    assert samples[-1].linear_acceleration.z == pytest.approx(9.80665)
    std = 0. if model == "B6" else math.radians(2.)
    assert samples[-1].orientation_covariance[0] == pytest.approx(std ** 2)
    if model != "B6":
        assert raw and raw[-1].vector.x == 5.
    if model == "TB100":
        assert fields[-1].magnetic_field.x == pytest.approx(5.e-9)
    else:
        assert not fields


@pytest.fixture
def direct(start):
    """Real nonblocking serial and ROS guard, with a PTY owned by this test."""
    master, slave = pty.openpty()
    node = SerialNode("serial_probe", namespace=f"/hexapod_sim/direct_{os.getpid()}",
                      cli_args=["--ros-args", "-p", "port:=" + os.ttyname(slave),
                                "-p", f"test_pty_fd:={master}"])
    fds = [master, slave]
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def until(condition):
        deadline = time.monotonic() + 3.
        while not condition():
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=.02)

    try:
        yield node, fds, until
    finally:
        executor.remove_node(node)
        executor.shutdown()
        watch = node._watch
        node.destroy_node()
        for fd in fds:
            os.close(fd)
        assert not node.port.is_open
        assert not watch or not watch.is_alive()


def test_one_pending_read_and_no_unread_loss(direct, monkeypatch):
    node, fds, until = direct
    node.open_port([])
    assert node.get_parameter("event_driven_read").value
    assert not list(node.timers)
    watch = node._watch
    triggers, reads, processed = [], [], bytearray()
    retried = threading.Event()
    notified = threading.Event()
    notify = watch.notify
    read = node.port.read

    def trigger():
        triggers.append((threading.current_thread(), time.monotonic()))
        notify()
        notified.set()
        if len(triggers) >= 3:
            retried.set()

    def read_one(_):
        reads.append(threading.current_thread())
        return read(1)

    def receive(chunk):
        assert threading.current_thread() is threading.main_thread()
        processed.extend(chunk)

    node.process = receive
    monkeypatch.setattr(watch, "notify", trigger)
    monkeypatch.setattr(node.port, "read", read_one)
    os.write(fds[0], b"abc")
    assert notified.wait(2.)
    os.write(fds[0], b"def")
    assert retried.wait(2.) and watch.pending.is_set() and not processed and not reads
    assert all(b[1] - a[1] >= .019 for a, b in zip(triggers, triggers[1:]))
    until(lambda: processed == b"abcdef")
    node._on_ready()  # A delayed duplicate wakeup cannot issue another read.
    assert reads == [threading.main_thread()] * 6
    assert all(thread is watch for thread, _ in triggers)


@pytest.mark.parametrize("case", ["hangup", "read", "write", "pending", "idle"])
def test_serial_stop(direct, monkeypatch, case):
    node, fds, until = direct
    node.open_port([])
    watch = node._watch
    close = node.port.close
    closed = []

    def check_close():
        assert not watch.is_alive()
        closed.append(True)
        close()

    def error(_):
        assert threading.current_thread() is threading.main_thread()
        raise OSError("injected I/O failure")

    monkeypatch.setattr(node.port, "close", check_close)
    if case == "idle":
        return  # Fixture destroys an idle node.
    if case == "hangup":
        os.close(fds.pop(0))
    else:
        pending = threading.Event()
        notify = watch.notify

        def trigger():
            notify()
            pending.set()

        monkeypatch.setattr(watch, "notify", trigger)
        os.write(fds[0], b"data")
        assert pending.wait(2.)
        if case == "pending":
            return  # Destroy before the executor consumes the trigger.
        if case == "read":
            monkeypatch.setattr(node.port, "read", error)
        else:
            monkeypatch.setattr(node.port, "write", error)
            node.write(b"command")
    until(lambda: not node.port.is_open)
    assert closed and not watch.is_alive()
    assert node._watch is None and node._read_guard is None
    node.write(b"no reconnect")
    assert not node.port.is_open


def test_failed_watcher_start_reclaims_port(direct, monkeypatch):
    node, _, _ = direct
    started = []
    start_watch = _ReadWatch.start

    def fail_after_start(watch):
        start_watch(watch)
        started.append(watch)
        raise RuntimeError("injected startup error")

    monkeypatch.setattr(_ReadWatch, "start", fail_after_start)
    with pytest.raises(RuntimeError, match="startup error"):
        node.open_port([])
    assert len(started) == 1 and not started[0].is_alive()
    assert not node.port.is_open and node._read_guard is None and node._watch is None


@pytest.mark.parametrize("case", ["burst", "hangup", "stop"])
def test_missing_first_guard_notification(direct, monkeypatch, case):
    node, fds, until = direct
    node.open_port([])
    watch = node._watch
    notify = watch.notify
    attempts = []
    lost = threading.Event()

    def drop_first():
        attempts.append(time.monotonic())
        if len(attempts) == 1 or case == "stop":
            lost.set()
            return
        notify()

    monkeypatch.setattr(watch, "notify", drop_first)
    burst = bytes(range(256)) * 4
    received = bytearray()

    def process(chunk):
        received.extend(chunk)
        if len(received) % len(burst) == 0 and len(received) < len(burst) * 16:
            assert os.write(fds[0], burst) == len(burst)

    node.process = process
    if case == "hangup":
        os.close(fds.pop(0))
    else:
        assert os.write(fds[0], burst) == len(burst)
    assert lost.wait(2.)
    if case == "stop":
        assert watch.pending.is_set() and not watch.ack.is_set()
        node.close_port()
        assert not watch.is_alive() and not node.port.is_open
        node._on_ready()
        assert not received
        return
    if case == "hangup":
        until(lambda: not node.port.is_open)
        assert not received and not watch.is_alive() and watch.error is not None
    else:
        until(lambda: len(received) >= len(burst) * 16)
        assert received == burst * 16
    assert len(attempts) >= 2 and attempts[1] - attempts[0] >= .019
