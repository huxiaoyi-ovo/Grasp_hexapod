"""Stamped Joy to semantic RemoteCmd only. The BT is the sole motion client."""

import math
import time

from grasp_hexapod_runtime.runner import run_node
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from grasp_hexapod_msgs.msg import RemoteCmd

JOY = "joy"
REMOTE = "grasp_hexapod/remote_cmd"
MAX_AGE = .2
DEADZONE = .10


def velocity(vx, vy, yaw):
    if not all(math.isfinite(v) for v in (vx, vy, yaw)):
        return 0., 0., 0.
    norm = math.hypot(vx, vy)
    scale = .20 / norm if norm > .20 else 1.
    return vx * scale, vy * scale, max(-.5, min(.5, yaw))


class RemoteMapper:
    def __init__(self):
        self.buttons = [0] * 5
        self.last_stamp = 0
        self.neutral_required = False

    def stop(self):
        self.neutral_required = True
        return RemoteCmd(mode="idle")

    def map(self, joy, now):
        stamp = joy.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if (ns <= self.last_stamp or stamp.nanosec >= 1_000_000_000 or not 0 <= now - ns <= MAX_AGE * 1e9
                or len(joy.axes) < 4 or len(joy.buttons) < 5
                or not all(math.isfinite(v) for v in joy.axes)
                or any(v not in (0, 1) for v in joy.buttons)):
            return self.stop()
        self.last_stamp = ns
        buttons = joy.buttons[:5]
        a, b, x, y, _ = [bool(v and not prev) for v, prev in zip(buttons, self.buttons)]
        self.buttons = buttons
        cmd = RemoteCmd(mode="idle", enable_edge=a, reset_edge=b, climb_edge=x, dock_edge=y)
        axes = [v if abs(v) >= DEADZONE else 0. for v in (joy.axes[1], -joy.axes[0], joy.axes[3])]
        if buttons[1] or sum(buttons[2:5]) > 1:
            self.neutral_required = True
        if self.neutral_required:
            if not any(buttons) and not any(axes):
                self.neutral_required = False
            return cmd
        if buttons[4]:
            cmd.mode = "home"
        elif buttons[2]:
            cmd.mode = "climb"
        elif buttons[3]:
            cmd.mode = "dock"
        elif any(axes):
            cmd.mode = "walk"
            cmd.vx, cmd.vy, cmd.vyaw = velocity(*axes)
        return cmd


class JoyBridge(Node):
    def __init__(self, **kwargs):
        kwargs.setdefault("namespace", "/hexapod_sim")
        super().__init__("remote_control", **kwargs)
        prefix = self.get_namespace() + "/"
        names = {self.resolve_topic_name(k) for k in (JOY, REMOTE)}
        if (not prefix.startswith("/hexapod_sim/") or len(names) != 2
                or not all(n.startswith(prefix) for n in names)):
            raise ValueError("Joy endpoints must remain in the current /hexapod_sim namespace")
        self.mapper = RemoteMapper()
        self.last = None
        self.pub = self.create_publisher(RemoteCmd, REMOTE, 10)
        self.create_subscription(Joy, JOY, self.receive, qos_profile_sensor_data)
        self.create_timer(.02, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, msg):
        self.last = time.monotonic()
        self.pub.publish(self.mapper.map(msg, self.get_clock().now().nanoseconds))

    def watchdog(self):
        if self.last is not None and time.monotonic() - self.last > MAX_AGE:
            self.last = None
            self.pub.publish(self.mapper.stop())


def main():
    run_node(JoyBridge)
