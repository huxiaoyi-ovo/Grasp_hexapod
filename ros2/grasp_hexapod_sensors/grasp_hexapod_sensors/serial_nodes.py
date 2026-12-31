"""Explicit device selection. Simulation can open only a caller-owned PTY pair."""

import fcntl
import math
import os
from pathlib import Path
import re
import select
import stat
import struct
import threading
import time

from geometry_msgs.msg import Vector3, Quaternion, Vector3Stamped
from sensor_msgs.msg import Imu, MagneticField, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, Float64, Int32, String, UInt8MultiArray
from grasp_hexapod_msgs.msg import EncoderState
import serial

from .common import FIX, IMU, SensorNode, positive, simulated
from .protocols import (Encoder, GGA_QUERY, HandsFree, LineStream, lora_command, lora_status,
                        parse_nmea, valid_rtcm)

ENCODER = "grasp_hexapod/encoder_state"
LANDING = "grasp_hexapod/landing_confirmed"
MAG = "grasp_hexapod/mag"
MAG_RAW = "grasp_hexapod/mag_raw"


def checked_device(ns, port, hardware, master):
    if not port or not port.startswith("/dev/"):
        raise ValueError("explicit serial port required")
    if simulated(ns):
        if hardware or master < 3 or not re.fullmatch(r"/dev/pts/[0-9]+", port):
            raise ValueError("simulation requires a caller-owned PTY and test_pty_fd")
        # TIOCGPTN returns the paired slave number for the inherited Linux master.
        number, = struct.unpack("I", fcntl.ioctl(master, 0x80045430, bytes(4)))
        if port != f"/dev/pts/{number}" or os.path.realpath(port) != port:
            raise ValueError("test_pty_fd and port do not form a PTY pair")
        return port
    if not hardware or ns == "/" or master != -1:
        raise ValueError("hardware requires a dedicated namespace and enable_hardware")
    device = Path(port).resolve(strict=True)
    if (not re.fullmatch(r"/dev/tty(?:USB|ACM|THS|AMA|S)[0-9]+", str(device))
            or not stat.S_ISCHR(device.stat().st_mode)):
        raise ValueError("expected a serial character device")
    return str(device)


class _ReadWatch(threading.Thread):
    """Keep one readiness event outstanding. A guard wakeup can be coalesced or lost."""

    def __init__(self, fd, notify):
        super().__init__(name=f"serial-watch-{fd}")
        self.poller = select.poll()
        self.poller.register(fd, select.POLLIN)
        self.notify = notify
        self.stopping = threading.Event()
        self.pending = threading.Event()
        self.ack = threading.Event()
        self.error = None

    def run(self):
        while not self.stopping.is_set():
            try:
                ready = self.poller.poll(50)
                if not ready:
                    continue
                flags = ready[0][1]
                if flags & (select.POLLHUP | select.POLLERR | select.POLLNVAL):
                    self.error = OSError(f"serial poll failure (flags={flags:#x})")
            except (OSError, ValueError) as exc:
                self.error = exc
            self.ack.clear()
            self.pending.set()
            # Retry this same guard, including for hangups. Do not poll again
            # until the executor finishes the read or asks us to stop.
            while not self.stopping.is_set():
                if self.pending.is_set():
                    self.notify()
                if self.ack.wait(.020):
                    break
            if self.error is not None:
                return

    def claim(self):
        # Only the single-threaded executor consumes this event. Any delayed
        # guard callback must claim fresh readiness before touching the port.
        if self.stopping.is_set() or not self.pending.is_set():
            return False
        self.pending.clear()
        return True

    def stop(self):
        self.stopping.set()
        self.ack.set()
        if self.ident is not None:
            self.join()


class SerialNode(SensorNode):
    def open_port(self, names, default_baud=115200):
        self.check_topics(names)
        port = self.declare_parameter("port", "").value
        hardware = self.declare_parameter("enable_hardware", False).value
        master = self.declare_parameter("test_pty_fd", -1).value
        baud = self.declare_parameter("baudrate", default_baud).value
        device = checked_device(self.get_namespace(), port, hardware, master)
        events = self.declare_parameter("event_driven_read", simulated(self.get_namespace())).value
        self._watch = self._read_guard = None
        self.port = serial.Serial(device, positive(baud, "baudrate"), timeout=0,
                                  write_timeout=.1, exclusive=True)
        try:
            if events:
                self._read_guard = self.create_guard_condition(self._on_ready)
                self._watch = _ReadWatch(self.port.fileno(), self._read_guard.trigger)
                self._watch.start()
            else:
                self.create_timer(.005, self.read_port, clock=self.steady)
        except BaseException:
            self.close_port()
            raise

    def _on_ready(self):
        watch = self._watch
        if watch is None or not watch.claim():
            return
        try:
            if watch.error is not None:
                self.failed(watch.error)
            else:
                self.read_port()
        finally:
            watch.ack.set()

    def read_port(self):
        if not self.port.is_open:
            return
        try:
            chunk = self.port.read(8192)
        except OSError as exc:
            self.failed(exc)
            return
        if chunk:
            self.process(chunk)

    def write(self, data):
        if not self.port.is_open:
            return
        try:
            if self.port.write(data) != len(data):
                raise OSError("short serial write")
        except OSError as exc:
            self.failed(exc)

    def close_port(self):
        if not hasattr(self, "port"):
            return
        if self._watch is not None:
            self._watch.stop()
            self._watch = None
        try:
            if self._read_guard is not None:
                self.destroy_guard_condition(self._read_guard)
                self._read_guard = None
        finally:
            self.port.close()

    def failed(self, exc):
        self.close_port()
        self.get_logger().error(f"serial I/O stopped: {exc}")

    def destroy_node(self):
        self.close_port()
        return super().destroy_node()


class EncoderNode(SerialNode):
    def __init__(self):
        super().__init__("encoder_node")
        self.decoder = Encoder(self.declare_parameter("slave_id", 0).value,
                               self.declare_parameter("start_reg", 0).value,
                               self.declare_parameter("reg_count", 2).value)
        self.units = self.declare_parameter("units", "deg").value
        if self.units not in ("deg", "rad"):
            raise ValueError("encoder units must be deg or rad")
        hz = positive(self.declare_parameter("poll_hz", 10.).value, "poll_hz")
        self.timeout = positive(self.declare_parameter("max_age_s", .2).value, "max_age_s")
        self.last_good = None
        self.sample = EncoderState(angle=float("nan"))
        self.state = self.create_publisher(EncoderState, ENCODER, 5)
        self.landed = self.create_publisher(Bool, LANDING, 1)
        self.raw = self.create_publisher(Int32, "encoder_raw", 5)
        self.angle = self.create_publisher(Float64, "encoder_angle", 5)
        self.open_port([ENCODER, LANDING, "encoder_raw", "encoder_angle"])
        try:
            self.create_timer(1. / hz, lambda: self.write(self.decoder.query), clock=self.steady)
            self.create_timer(min(.05, self.timeout / 2.), self.expire, clock=self.steady)
        except BaseException:
            self.close_port()
            raise

    def expire(self):
        if (not self.port.is_open or self.last_good is None
                or time.monotonic() - self.last_good > self.timeout):
            self.publish_sample(None)

    def process(self, chunk):
        for raw in self.decoder.feed(chunk):
            self.publish_sample(raw)

    def publish_sample(self, raw):
        if raw is None:
            self.last_good = None
            self.sample.landed = False
            self.sample.angle = float("nan")
            self.sample.reason = "无数据或校验失败"
        else:
            self.last_good = time.monotonic()
            self.sample.header.stamp = self.get_clock().now().to_msg()
            degrees = raw * 360. / 262144
            self.sample.angle = degrees
            self.sample.landed = 90. <= degrees <= 180.
            self.sample.reason = "已落地" if self.sample.landed else "未落地"
            self.raw.publish(Int32(data=raw))
            self.angle.publish(Float64(data=degrees if self.units == "deg" else math.radians(degrees)))
        self.state.publish(self.sample)
        self.landed.publish(Bool(data=self.sample.landed))


class LoRaNode(SerialNode):
    def __init__(self):
        super().__init__("lora_node")
        self.lines = LineStream(b"CMD,")
        self.commands = self.create_publisher(String, "lora/command", 10)
        self.create_subscription(String, "lora/status", self.send_status, 10)
        self.open_port(["lora/command", "lora/status"])

    def send_status(self, msg):
        frame = lora_status(msg.data)
        if frame is not None:
            self.write(frame)

    def process(self, chunk):
        for line in self.lines.feed(chunk):
            command = lora_command(line)
            if command is not None:
                self.commands.publish(String(data=command))


class GpsNode(SerialNode):
    def __init__(self):
        super().__init__("gps_node")
        self.lines = LineStream(b"$")
        self.frame = self.declare_parameter("frame_id", "gps").value
        self.cov_age = positive(self.declare_parameter("gst_max_age_s", 1.).value, "gst_max_age_s")
        period = positive(self.declare_parameter("ask_period", 3.).value, "ask_period")
        self.uncertainty = None
        self.fix = self.create_publisher(NavSatFix, FIX, 10)
        self.gga = self.create_publisher(String, "nmea/gga", 10)
        if self.declare_parameter("enable_rtcm", False).value:
            self.create_subscription(UInt8MultiArray, "nmea/rtcm", self.send_rtcm, 10)
        self.open_port([FIX, "nmea/gga", "nmea/rtcm"])
        try:
            self.write(GGA_QUERY)
            self.create_timer(period, lambda: self.write(GGA_QUERY), clock=self.steady)
        except BaseException:
            self.close_port()
            raise

    def send_rtcm(self, msg):
        frame = bytes(msg.data)
        if valid_rtcm(frame):
            self.write(frame)

    def process(self, chunk):
        for line in self.lines.feed(chunk):
            parsed = parse_nmea(line)
            if parsed is None:
                if line.startswith((b"$GNGSTH", b"$GPGSTH")):
                    self.uncertainty = None
                continue
            kind, utc, data = parsed
            if kind == "GSTH":
                self.uncertainty = (time.monotonic(), utc, data)
                continue
            lat, lon, alt, status = data
            msg = NavSatFix(latitude=lat, longitude=lon, altitude=alt)
            msg.header.frame_id = self.frame
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.status.status = status
            msg.status.service = NavSatStatus.SERVICE_GPS
            if status >= 0:
                self.gga.publish(String(data=line.decode("ascii")))
            else:
                self.uncertainty = None
            if self.uncertainty:
                received, source_utc, (east, north, up) = self.uncertainty
                delta = abs(utc - source_utc)
                if (time.monotonic() - received <= self.cov_age
                        and min(delta, 86400. - delta) <= self.cov_age):
                    msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
                    msg.position_covariance = [east, 0., 0., 0., north, 0., 0., 0., up]
            self.fix.publish(msg)


def vector(values):
    return Vector3(x=float(values[0]), y=float(values[1]), z=float(values[2]))


class ImuNode(SerialNode):
    def __init__(self):
        super().__init__("imu_node")
        model = self.declare_parameter("model", "A9").value.upper()
        self.decoder = HandsFree(model, self.declare_parameter("gra_normalization", False).value)
        std = self.declare_parameter("orientation_std_deg", 0.).value
        # The TB100 reference specifies 0.001 microtesla per count. The A9/B9
        # references provide raw values without a calibrated magnetic scale.
        self.scale = self.declare_parameter("mag_scale_tesla", 1e-9 if model == "TB100" else 0.).value
        if min(std, self.scale) < 0 or not math.isfinite(std + self.scale):
            raise ValueError("invalid IMU uncertainty or magnetic scale")
        self.variance = math.radians(std) ** 2
        self.imu = self.create_publisher(Imu, IMU, 10)
        self.raw = self.create_publisher(Vector3Stamped, MAG_RAW, 10)
        self.mag = self.create_publisher(MagneticField, MAG, 10)
        self.open_port([IMU, MAG_RAW, MAG], default_baud=921600)

    def process(self, chunk):
        for (x, y, z, w), gyro, accel, raw in self.decoder.feed(chunk, time.monotonic()):
            msg = Imu()
            msg.header.frame_id = "imu_link"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.orientation = Quaternion(x=x, y=y, z=z, w=w)
            # All-zero covariance means unknown, as defined by sensor_msgs/Imu.
            for idx in (0, 4, 8):
                msg.orientation_covariance[idx] = self.variance
            msg.angular_velocity = vector(gyro)
            msg.linear_acceleration = vector(accel)
            self.imu.publish(msg)
            if raw is not None:
                self.raw.publish(Vector3Stamped(header=msg.header, vector=vector(raw)))
                if self.scale:
                    values = [v * self.scale for v in raw]
                    self.mag.publish(MagneticField(header=msg.header, magnetic_field=vector(values)))
