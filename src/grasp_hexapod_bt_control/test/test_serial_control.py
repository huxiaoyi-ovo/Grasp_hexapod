"""Installed controller and serial drivers on two verified, process-owned PTYs only."""
import fcntl
import importlib.util
import math
import os
from pathlib import Path
import struct
import time
import unittest
import uuid

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from grasp_hexapod_msgs.srv import GripperAct, SwitchMode
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import launch_testing.asserts
import rclpy
from sensor_msgs.msg import JointState

# Load just the existing packet emulator. No external port or launch argument is accepted.
path = Path(get_package_share_directory("grasp_hexapod_servo")) / "test/serial_fixture.py"
spec = importlib.util.spec_from_file_location("serial_fixture", path)
fixture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture)
TIOCGPTN = 0x80045430
LEGS = ("lf", "lm", "lb", "rf", "rm", "rb")
REMAPS = [("/rosout", "rosout"), ("/parameter_events", "parameter_events"), ("/clock", "clock")]


def verified_port(bus):
    number, = struct.unpack("I", fcntl.ioctl(bus.master, TIOCGPTN, bytes(4)))
    expected = f"/dev/pts/{number}"
    if (not os.isatty(bus.master) or not os.isatty(bus.slave)
            or os.ttyname(bus.slave) != expected or bus.port != expected
            or not os.path.samestat(os.fstat(bus.slave), os.stat(expected))):
        raise RuntimeError("refusing an unverified PTY pair")
    return expected


def generate_test_description():
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ.pop("ROS_DISCOVERY_SERVER", None)
    os.environ.pop("ROS_STATIC_PEERS", None)
    ns = "/test_pty_control_" + uuid.uuid4().hex
    buses = []
    try:
        buses.append(fixture.Bus())
        buses.append(fixture.Bus())
        ports = [verified_port(bus) for bus in buses]
        if ports[0] == ports[1]:
            raise RuntimeError("two separate PTYs required")
        nodes = [Node(
            package="grasp_hexapod_servo", executable="servo_node", name="servo_" + side,
            namespace=ns, output="screen", remappings=REMAPS,
            parameters=[{"side": side, "backend": "serial", "port": port,
                         "enable_hardware": True, "sync_to_targets": True}])
            for side, port in zip(("left", "right"), ports)]
        nodes.append(Node(package="grasp_hexapod_bt_control", executable="bt_control_node",
                          namespace=ns, output="screen", remappings=REMAPS))
        for bus in buses:
            bus.worker.start()
    except Exception:
        for bus in buses:
            if bus.worker.ident is None:
                os.close(bus.master)
                os.close(bus.slave)
            else:
                bus.close()
        raise
    return LaunchDescription(nodes + [launch_testing.actions.ReadyToTest()]), {
        "buses": buses, "ns": ns}


def leg_moves(bus):
    return [(sid, int.from_bytes(data[:2], "little"))
            for sid, cmd, data in bus.writes if cmd == 1 and sid != 99]


class TestSerialControl(unittest.TestCase):
    def test_control(self, buses, ns):
        left, right = buses
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        args = ["--ros-args"]
        for source, dest in REMAPS:
            args.extend(["-r", source + ":=" + dest])
        node = rclpy.create_node("probe", namespace=ns, cli_args=args)
        self.addCleanup(node.destroy_node)
        frames = {leg: [] for leg in LEGS}
        for leg, samples in frames.items():
            node.create_subscription(JointState, leg + "_pos", samples.append, 10)
        switch = node.create_client(SwitchMode, "grasp_hexapod/switch_mode")
        grip = node.create_client(GripperAct, "grasp_hexapod/gripper_act")
        velocity = node.create_publisher(Twist, "cmd_vel", 1)
        cmd = Twist()
        cmd.linear.x = 0.04
        streaming = False

        def stream():
            if streaming:
                velocity.publish(cmd)

        node.create_timer(0.03, stream)

        def wait(check, timeout=8.0):
            end = time.monotonic() + timeout
            while not check():
                self.assertLess(time.monotonic(), end, "timed out waiting for ROS or PTY feedback")
                rclpy.spin_once(node, timeout_sec=0.01)

        def spin(seconds):
            end = time.monotonic() + seconds
            wait(lambda: time.monotonic() >= end)

        def call(mode):
            return switch.call_async(SwitchMode.Request(target_mode=mode))

        def result(future, success=True):
            wait(future.done, 10.0)
            response = future.result()
            self.assertEqual(response.success, success, response.message)
            return response.message

        def move_counts():
            return [len(leg_moves(bus)) for bus in buses]

        def stopped():
            spin(0.2)
            counts = move_counts()
            spin(0.4)
            self.assertEqual(move_counts(), counts)
            return counts

        wait(lambda: switch.service_is_ready() and grip.service_is_ready()
             and velocity.get_subscription_count() and min(map(len, frames.values())) >= 6, 15.0)
        for leg, samples in frames.items():
            for msg in samples:
                self.assertEqual(msg.name, [f"{leg}_{joint}_joint" for joint in ("thigh", "knee", "ankle")])
                self.assertEqual(len(msg.position), 3)
                self.assertTrue(all(map(math.isfinite, msg.position)))
                self.assertGreater(msg.header.stamp.sec, 0)
        self.assertIn("home", result(call("walk"), False))
        self.assertEqual(left.writes + right.writes, [])
        print("six legs ready, no startup writes, walk rejected before home", flush=True)
        result(call("home"))
        spin(0.15)
        initial = [dict(bus.positions) for bus in buses]
        for board, first in zip(initial, (1, 10)):
            self.assertTrue(set(range(first, first + 9)).issubset(board))
        counts = move_counts()
        streaming = True
        spin(0.15)
        walk = call("walk")

        def changes():
            return [sum(pulse != pose[sid] for sid, pulse in leg_moves(bus)[count:])
                    for pose, bus, count in zip(initial, buses, counts)]

        wait(lambda: min(changes()) >= 9)
        starts = {leg: len(frames[leg]) for leg in ("lf", "rf")}
        spin(1.2)
        for leg, start in starts.items():
            stamps = [msg.header.stamp for msg in frames[leg][start:]]
            self.assertGreaterEqual(len(stamps), 10)
            dt = stamps[-1].sec - stamps[0].sec + (stamps[-1].nanosec - stamps[0].nanosec) * 1e-9
            print(leg, "synchronized PTY feedback Hz", (len(stamps) - 1) / dt, flush=True)
        self.assertFalse(walk.done())
        streaming = False
        self.assertIn("cmd_vel", result(walk, False))
        print("changed leg pulses during walk", changes(), "stopped counts", stopped(), flush=True)

        result(call("home"))
        result(grip.call_async(GripperAct.Request(action="clamp")))
        self.assertEqual(left.positions[99], 840)
        result(call("release"))
        self.assertEqual(left.positions[99], 683)
        print("gripper clamp 840, release 683", flush=True)

        streaming = True
        spin(0.15)
        walk = call("walk")
        spin(0.45)
        self.assertFalse(walk.done())
        right.drop_feedback = True
        self.assertIn("feedback", result(walk, False))
        counts = stopped()
        before = {leg: len(frames[leg]) for leg in LEGS[3:]}
        right.drop_feedback = False
        wait(lambda: all(len(frames[leg]) >= n + 6 for leg, n in before.items()))
        self.assertEqual(stopped(), counts)  # cmd_vel still live, no spontaneous restart.
        self.assertIn("home", result(call("walk"), False))
        streaming = False
        result(call("home"))
        print("right feedback recovered, no automatic restart, home required and accepted", flush=True)


@launch_testing.post_shutdown_test()
class TestCleanup(unittest.TestCase):
    def test_shutdown(self, buses, proc_info):
        for bus in buses:
            bus.close()
        for bus in buses:
            self.assertFalse(bus.worker.is_alive())
            self.assertEqual(bus.errors, [])
        launch_testing.asserts.assertExitCodes(proc_info)
