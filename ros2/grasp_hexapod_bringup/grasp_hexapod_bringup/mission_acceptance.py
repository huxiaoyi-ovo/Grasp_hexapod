"""Opt-in end-to-end run. Four local PTYs exercise the installed serial drivers."""

import argparse
from collections import Counter
from contextlib import suppress
from functools import reduce
from operator import xor
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import sys
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, Twist
from grasp_hexapod_msgs.msg import BtStateArray, EncoderState, ModeStatus, SensorHealthArray
from grasp_hexapod_msgs.srv import SwitchMode
from grasp_hexapod_sensors.protocols import modbus_crc
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, NavSatFix
from std_msgs.msg import Bool, Float64MultiArray, String
from xiaolan_yolo_detection.msg import PerceptionStatus, TagDetection, XiaolanTarget

from .common import HOLD, LEGS, MODE, SWITCH, local_environment
from .sequence import Feedback
from .sim_inputs import ENCODER, IMU, LOCK, REFERENCE, XIAOLAN, Images, fixes

SENSORS = "grasp_hexapod_sensors"


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def nmea(text):
    data = text.encode("ascii")
    return b"$" + data + b"*%02X\r\n" % reduce(xor, data, 0)


def lora(data):
    return data + b"*%02X\r\n" % (sum(data) % 256)


def encoder_frame(landed):
    body = b"\0\x03\x04" + struct.pack(">I", 90063 if landed else 0)
    return body + modbus_crc(body)


def imu_frame(q):
    body = bytearray(64)
    struct.pack_into("<4i", body, 12, *(round(v * 1.e7) for v in (q.w, q.x, q.y, q.z)))
    struct.pack_into("<3i", body, 40, 0, 0, 100000)
    packet = b"\x44\0\0\0\0" + body
    return b"\xaa\x55" + packet + modbus_crc(packet)


def gps_frame(base, tick, good):
    utc = "12%02d%02d.%02d" % ((tick // 6000) % 60, (tick // 100) % 60, tick % 100)
    lat = int(base.latitude) * 100 + (base.latitude % 1.) * 60
    lon = int(base.longitude) * 100 + (base.longitude % 1.) * 60
    height_std = "0.01" if good else "0.30"
    return (nmea(f"GNGSTH,{utc},1.0,0.03,0.03,0,0.01,0.01,{height_std}") +
            nmea(f"GNGGA,{utc},{lat:013.8f},N,{lon:014.8f},E,4,12,0.8,{base.altitude-2.:.6f},M,2.0,M,,"))


def child_name(proc):
    if proc.args[:2] == ["ros2", "launch"]:
        return "/".join(proc.args[2:4])
    return Path(proc.args[0]).name


def stop_children(processes, log):
    errors, late = [], []
    for proc in processes:
        if proc.poll() is not None:
            errors.append(f"{child_name(proc)} exited early ({proc.returncode})")
            continue
        with suppress(ProcessLookupError):
            proc.send_signal(signal.SIGINT)
    end = time.monotonic() + 8.
    for proc in processes:
        try:
            proc.wait(timeout=max(0., end - time.monotonic()))
        except subprocess.TimeoutExpired:
            errors.append(f"{child_name(proc)} shutdown timeout")
            late.append(proc)

    # Only start_new_session children that missed the deadline may be escalated.
    # Their launch process can exit on TERM while a descendant still needs KILL.
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for proc in late:
            if proc.pid <= 1 or proc.pid == os.getpgrp():
                errors.append(f"{child_name(proc)} unexpected process group")
                continue
            with suppress(ProcessLookupError):
                if proc.poll() is not None:
                    os.killpg(proc.pid, 0)
                os.killpg(proc.pid, sig)
        for proc in late:
            with suppress(subprocess.TimeoutExpired):
                proc.wait(timeout=1.)
    for proc in processes:
        code = proc.poll()
        log("cleanup", child_name(proc), "pid", proc.pid, "exit", code)
        if code != 0:
            errors.append(f"{child_name(proc)} exit {code}")
    return errors


class Acceptance(Node):
    def __init__(self, direct):
        ns = "/hexapod_sim/acceptance_" + uuid.uuid4().hex[:12]
        super().__init__("exercise", namespace=ns)
        try:
            self.configure(ns, direct)
        except BaseException:
            self.destroy_node()
            raise

    def configure(self, ns, direct):
        self.ns = ns
        self.started = time.monotonic()
        self.log("namespace", ns)
        self.processes, self.ports, self.wire = [], {}, {}
        self.received, self.commands, self.history = [], [], []
        self.counts, self.holds = Counter(), Counter()
        self.latest = {}
        self.feedback = Feedback()
        self.encoder = self.rtk = self.front = True
        self.landed = self.walking = False
        self.reference = PoseStamped()
        self.reference.pose.orientation.w = 1.
        self.images = Images(self)
        self.board = self.create_publisher(NavSatFix, XIAOLAN, 2)
        self.lock = self.create_publisher(Bool, LOCK, 2)
        if direct:
            self.velocity = self.create_publisher(Twist, "cmd_vel", 2)
            self.create_timer(.03, self.drive)
        self.client = self.create_client(SwitchMode, SWITCH)
        for leg in LEGS:
            self.create_subscription(JointState, leg + "_pos", lambda msg, leg=leg:
                                     self.feedback.accept(leg, msg, self.now(), time.monotonic()), 2)
        for name, topic, kind in (
                ("tag", "xiaolan/tag_detections", TagDetection),
                ("target", "xiaolan/target", XiaolanTarget),
                ("vision", "xiaolan/perception_status", PerceptionStatus),
                ("health", "grasp_hexapod/sensor_health", SensorHealthArray),
                ("pose", "grasp_hexapod/navigation/base_pose", PoseStamped),
                ("bt", "grasp_hexapod/bt_state", BtStateArray),
                ("op", "lora/command", String), ("imu", IMU, Imu),
                ("encoder", ENCODER, EncoderState), ("gps", "fix", NavSatFix)):
            self.create_subscription(kind, topic, lambda msg, name=name: self.observe(name, msg), 5)
        self.create_subscription(PoseStamped, REFERENCE, lambda m: setattr(self, "reference", m), 1)
        self.create_subscription(ModeStatus, MODE, self.status, 30)
        self.create_subscription(Float64MultiArray, "rm_des", lambda m: self.commands.append(tuple(m.data)), 10)
        self.create_subscription(String, "lora/status", self.report, 20)
        self.create_subscription(String, HOLD, lambda m: self.holds.update([m.data]), 20)
        self.create_timer(.095, lambda: self.images.publish(
            self.get_clock().now().to_msg(), self.front, True))
        self.create_timer(.025, self.drain)
        self.create_timer(.05, self.stream)
        self.create_timer(1. / 80., self.attitude)

    def log(self, *parts):
        print(f"{time.monotonic()-self.started:7.2f}", *parts, flush=True)

    def now(self):
        return self.get_clock().now().nanoseconds

    def observe(self, name, msg):
        last = self.latest.get(name)
        if name == "bt" and (last is None or last.active_phase != msg.active_phase):
            self.log("BT", msg.active_phase, msg.mission_status)
        self.latest[name] = msg
        self.counts[name] += 1

    def report(self, msg):
        self.received.append(msg.data.split(",")[2])
        self.log("report", msg.data)

    def status(self, msg):
        if not self.history or (self.mode.run, self.mode.status, self.mode.message) != (
                msg.run, msg.status, msg.message):
            self.log(msg.run, msg.mode, msg.status, msg.message)
            self.history.append(msg)

    @property
    def mode(self):
        return self.history[-1]

    def start(self, argv, fds=()):
        self.processes.append(subprocess.Popen(argv, pass_fds=fds, start_new_session=True))

    def launch(self, package, filename, *args):
        self.start(["ros2", "launch", package, filename + ".launch.py", "namespace:=" + self.ns, *args])

    def attach(self, name, **params):
        master, slave = pty.openpty()
        self.ports[name] = master, slave
        os.set_blocking(master, False)
        self.wire[name] = bytearray()
        path = Path(get_package_prefix(SENSORS)) / "lib" / SENSORS / (name + "_node")
        argv = [str(path), "--ros-args", "-r", "__ns:=" + self.ns, "-p", "port:=" + os.ttyname(slave),
                "-p", "test_pty_fd:=" + str(master)]
        for key, value in params.items():
            argv += ["-p", f"{key}:={value}"]
        self.start(argv, (master,))

    def close(self):
        errors = []
        try:
            errors.extend(stop_children(self.processes, self.log))
        finally:
            for pair in self.ports.values():
                for fd in pair:
                    try:
                        os.close(fd)
                    except OSError as exc:
                        errors.append(f"PTY close failed: {exc}")
            self.ports.clear()
        require(not errors, ", ".join(errors))

    def drain(self):
        for device, (master, _) in self.ports.items():
            with suppress(BlockingIOError):
                self.wire[device].extend(os.read(master, 8192))

    def output(self, name, data):
        require(os.write(self.ports[name][0], data) == len(data), f"short PTY write {name}")

    def attitude(self):
        if self.count_publishers(IMU):
            self.output("imu", imu_frame(self.reference.pose.orientation))

    def stream(self):
        if self.encoder and self.count_publishers(ENCODER):
            self.output("encoder", encoder_frame(self.landed))
        board, base = fixes(self.get_clock().now().to_msg(), self.reference.pose.position, self.rtk)
        self.board.publish(board)
        if self.count_publishers("fix"):
            self.output("gps", gps_frame(base, int((time.monotonic() - self.started) * 100), self.rtk))

    def drive(self):
        if self.walking:
            msg = Twist()
            msg.linear.x = .04
            self.velocity.publish(msg)

    def wait(self, check, timeout=12.):
        end = time.monotonic() + timeout
        while not check():
            for proc in self.processes:
                code = proc.poll()
                require(code is None, f"child exited: {child_name(proc)} ({code})")
            require(time.monotonic() < end, f"timeout in {check.__code__.co_firstlineno}, "
                    f"mode {self.history[-1:]}, streams {self.counts}")
            rclpy.spin_once(self, timeout_sec=.02)

    def delay(self, seconds):
        end = time.monotonic() + seconds
        self.wait(lambda: time.monotonic() >= end, seconds + 1.)

    def issue(self, op):
        self.log("send", op)
        self.output("lora", lora(("CMD,HEX," + op + ",NOW").encode()))

    def phase(self, phase, timeout=15.):
        self.wait(lambda: self.latest["bt"].active_phase == phase, timeout)

    def startup(self, direct):
        self.launch("grasp_hexapod_bt_control", "control_only", "require_climb_monitor:=true",
                    "enable_sim_climb:=true", "enable_sim_dock:=true", "dock_image_is_rectified:=true")
        self.launch("xiaolan_yolo_detection", "xiaolan_yolo", "tag:=true", "detector:=false")
        self.launch(SENSORS, "navigation_rtk_imu", "simulation:=true")
        monitor = Path(get_package_prefix(SENSORS)) / "lib" / SENSORS / "sensor_health_monitor_native"
        self.start([str(monitor), "--ros-args", "-r", "__ns:=" + self.ns])
        self.attach("imu", model="TB100", orientation_std_deg=.6)
        self.attach("gps")
        self.attach("encoder", poll_hz=20.)
        self.attach("lora")
        self.wait(lambda: {"health", "pose", "vision", "target", "gps", "imu", "encoder"} <= self.latest.keys()
                  and self.counts["tag"] > 3 and self.latest["health"].sensors
                  and all(s.fresh and s.online for s in self.latest["health"].sensors)
                  and self.latest["vision"].state == PerceptionStatus.TARGET_VALID, 35.)
        require(abs(self.latest["pose"].pose.position.x + .55) < .0001, "navigation offset")
        tag = self.latest["tag"].pose.position
        require(abs(tag.x - .033) < .001 and abs(tag.z - .15) < .001
                and abs(self.latest["target"].z_target - .44) < .001, "tag or depth projection")
        if not direct:
            self.launch("grasp_hexapod_bt", "bt", "enable_tasks:=true")
        self.wait(lambda: self.feedback.ready(self.now(), time.monotonic()) and self.history
                  and self.client.service_is_ready() and self.lock.get_subscription_count()
                  and self.count_publishers("lora/command")
                  and (direct or ("bt" in self.latest and self.count_subscribers("lora/command") >= 2)), 30.)
        self.delay(3.2)
        self.output("lora", b"CMD,HEX,RECOVER,NOW*ZZ\r\n")
        self.delay(.4)
        require(not self.counts["op"] and not self.mode.run, "bad LoRa checksum accepted")
        self.log("PASS startup", self.counts)

    def assert_hold(self, seconds):
        self.delay(.3)
        index = len(self.commands)
        self.delay(seconds)
        require(len(set(self.commands[index:])) == 1, "pose changed or disappeared during hold")

    def reports(self, expected):
        # The BT snapshot, the STA topic and the PTY bytes travel independently.
        # Wait for complete lines on both channels before comparing exact order.
        self.wait(lambda: len(self.received) >= len(expected)
                  and self.wire["lora"].count(b"\n") >= len(expected), 4.)
        wire = bytes(self.wire["lora"]).splitlines()
        require(self.received == expected, self.received)
        require(all(lora(row.split(b"*")[0]).strip() == row for row in wire), "bad STA checksum")
        require([row.decode().split(",")[2] for row in wire] == expected, "STA mismatch")

    def mission(self):
        self.issue("RECOVER")
        self.issue("HOIST_DONE")
        self.issue("HOME")
        self.phase("WaitDeployment")
        self.issue("DEPLOY")
        self.phase("IsLandingConfirmed")
        self.landed = True
        self.wait(lambda: self.mode.mode == "approach" and self.mode.status == "running", 25.)
        self.rtk = False
        self.phase("WaitRtkPrecise")
        self.wait(lambda: self.mode.status == "paused")
        self.delay(1.1)
        self.rtk = True
        self.wait(lambda: self.mode.mode == "climb" and self.mode.status == "running", 35.)
        self.wait(lambda: self.mode.message == "climb:PREP")
        self.encoder = False
        self.phase("IsSensorDataOk")
        self.wait(lambda: self.mode.status == "paused")
        self.assert_hold(.6)
        self.encoder = True
        self.wait(lambda: self.mode.mode == "climb" and self.mode.status == "running")
        self.delay(1.)
        self.issue("PAUSE")
        self.wait(lambda: self.mode.status == "paused")
        self.assert_hold(1.)
        self.issue("RESUME")
        self.wait(lambda: self.mode.status == "running")
        self.wait(lambda: self.mode.mode == "dock", 190.)
        self.delay(.4)
        self.lock.publish(Bool(data=True))  # Probe the controller, bypassing sim_inject.
        self.wait(lambda: self.mode.message == "dock:aligned", 60.)
        self.delay(.6)
        require("CLAMPED" not in self.received and self.mode.message == "dock:aligned",
                "accepted early lock")
        self.lock.publish(Bool(data=True))
        self.phase("WaitWinchHoisted")
        self.reports(["LANDED", "CLAMPED"])
        self.issue("HOIST_DONE")
        self.phase("WaitHomeCmd")
        self.issue("HOME")
        self.wait(lambda: self.received[-1:] == ["DONE"])
        recovered = ["LANDED", "CLAMPED", "RESET_DONE", "DONE"]
        self.reports(recovered)
        self.wait(lambda: self.mode.mode == "home" and self.mode.status == "success"
                  and self.mode.run == 7 and self.holds["RESUME"] >= 3
                  and self.latest["bt"].mission_status == "DONE", 4.)
        modes = list({s.run: s.mode for s in self.history if s.run}.values())
        require(modes == ["home", "spin_search", "approach", "climb", "home", "dock", "home"], modes)
        require(any(s.message == "dock:clamp" for s in self.history), "no gripper clamp")
        require(self.holds["RESUME"] >= 3, self.holds)
        self.log("PASS recovery", modes, self.received)
        self.issue("RELEASE")
        self.phase("WaitDeployment")
        self.issue("DEPLOY")
        self.phase("WaitWinchHoisted")
        self.issue("HOIST_DONE")
        self.phase("WaitHomeCmd")
        self.issue("HOME")
        self.wait(lambda: self.received.count("DONE") == 2)
        released = recovered + ["RELEASED", "RESET_DONE", "DONE"]
        self.reports(released)
        self.wait(lambda: self.mode.mode == "home" and self.mode.status == "success"
                  and self.mode.run > 7 and self.latest["bt"].mission_status == "DONE", 4.)
        self.issue("RECOVER")
        self.wait(lambda: self.mode.mode == "home" and self.mode.message == "reset")
        self.issue("PAUSE")
        self.wait(lambda: self.mode.status == "paused")
        self.issue("ABORT")
        self.wait(lambda: self.received[-1:] == ["FAILED"] and self.mode.status == "failed")
        self.delay(.3)
        index = len(self.commands)
        self.delay(.7)
        require(len(self.commands) == index, "continued motion after abort")
        self.reports(released + ["FAILED"])
        self.wait(lambda: b"GPGGA 1\r\n" in self.wire["gps"]
                  and bytes.fromhex("000300000002c5da") in self.wire["encoder"], 4.)
        self.log("PASS release, abort and four PTYs", self.received, self.counts)

    def seven_modes(self):
        def call(mode):
            return self.client.call_async(SwitchMode.Request(target_mode=mode))

        def finish(future, timeout=15., success=True):
            self.wait(future.done, timeout)
            reply = future.result()
            require(reply.success == success, reply.message)
            return reply.message

        finish(call("home"))
        finish(call("release"))
        self.walking = True
        self.delay(.2)
        index = len(self.commands)
        walk = call("walk")
        self.wait(lambda: len(set(self.commands[index:])) > 3 and self.mode.mode == "walk"
                  and self.mode.status == "running", 4.)
        require(not walk.done(), "walk not active")
        home = call("home")
        require("preempted" in finish(walk, success=False), "missing preemption")
        self.walking = False
        finish(home)
        finish(call("spin_search"))
        require("tag alignment" in finish(call("approach"), 25.), "no tag alignment")
        self.front = False
        self.wait(lambda: self.latest["vision"].state == PerceptionStatus.FAULT
                  and not self.latest["target"].detected)
        finish(call("climb"), 190.)
        dock = call("dock")
        self.delay(.6)
        self.lock.publish(Bool(data=True))
        self.wait(lambda: self.mode.message == "dock:aligned" or dock.done(), 65.)
        self.delay(.55)
        require(not dock.done() and self.mode.message == "dock:aligned", "accepted early lock")
        self.lock.publish(Bool(data=True))
        finish(dock)
        self.wait(lambda: self.mode.mode == "dock" and self.mode.status == "success"
                  and any(s.message == "dock:clamp" for s in self.history), 4.)
        require(len({s.mode for s in self.history if s.run}) == 7, "expected all 7 modes")
        self.log("PASS all 7 modes", len(self.commands), "targets", self.counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--smoke", action="store_true", help="Verify startup only. Issue no tasks.")
    group.add_argument("--seven-modes", action="store_true", help="Use direct mode calls instead of BT.")
    args = parser.parse_args()
    # This executable and its descendants have a private Fast DDS profile.
    os.environ.update(local_environment(True))
    rclpy.init(args=[])
    exercise = None
    try:
        exercise = Acceptance(args.seven_modes)
        exercise.startup(args.seven_modes)
        if args.seven_modes:
            exercise.seven_modes()
        elif not args.smoke:
            exercise.mission()
    finally:
        # Report cleanup errors even on a failed run, without replacing the
        # mission's exception or skipping destruction of the remaining resources.
        failed = sys.exc_info()[0] is not None
        errors = []
        actions = [exercise.close, exercise.destroy_node] if exercise is not None else []
        for cleanup in [*actions, rclpy.try_shutdown]:
            try:
                cleanup()
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            detail = "cleanup failed: " + ", ".join(errors)
            if not failed:
                raise RuntimeError(detail)
            print(detail, file=sys.stderr, flush=True)
