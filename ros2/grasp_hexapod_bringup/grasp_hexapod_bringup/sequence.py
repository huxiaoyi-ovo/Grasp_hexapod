"""Serial SwitchMode calls, gated by installed mock boards and live feedback."""

from collections import deque
import math
import time

from grasp_hexapod_msgs.msg import ModeStatus
from grasp_hexapod_msgs.srv import SwitchMode
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .common import HOLD, LEGS, MODE, SWITCH, check_endpoints

CONTROLLER = "bt_control_node/get_parameters"
BOARDS = tuple(f"servo_{side}_node/get_parameters" for side in ("left", "right"))
# Same limits and half-step quantisation allowance as the scheduler.
THIGH_MIN = dict(zip(LEGS, (-1.047065850398866, -1.571, -.698, -1.571, -1.047065850398866, -.698)))
THIGH_MAX = dict(zip(LEGS, (1.571, 1.047065850398866, .698, 1.047065850398866, 1.571, .698)))


def sequence(phase1, home_before_dock, stop_after):
    modes = ["home", "spin_search", "approach"]
    if not phase1:
        modes.append("climb")
        if home_before_dock:
            modes.append("home")
        modes.append("dock")
    if stop_after:
        modes = modes[:modes.index(stop_after) + 1]
    return modes


def stamp(msg):
    t = msg.header.stamp
    return t.sec * 1_000_000_000 + t.nanosec if t.nanosec < 1_000_000_000 else 0


class Feedback:
    """Require a continuous window from each leg, not a latched sample."""

    def __init__(self):
        self.history = {leg: deque(maxlen=12) for leg in LEGS}
        self.last = dict.fromkeys(LEGS, 0)

    def accept(self, leg, msg, now, received):
        q = self.history[leg]
        timestamp = stamp(msg)
        angles = dict(zip(msg.name, msg.position))
        bounds = {"thigh": (THIGH_MIN[leg], THIGH_MAX[leg]),
                  "knee": (-2.094, 2.094), "ankle": (-2.094, 2.094)}
        if (len(msg.position) != 3 or len(msg.name) != 3 or timestamp <= self.last[leg]
                or not 0 <= now - timestamp <= 300000000
                or not all(low - .0021 <= angles.get(f"{leg}_{joint}_joint", math.nan) <= high + .0021
                           for joint, (low, high) in bounds.items())):
            q.clear()
            return
        if q and received - q[-1] > .12:
            q.clear()
        self.last[leg] = timestamp
        q.append(received)

    def ready(self, now, received):
        return (all(len(q) == q.maxlen and received - q[-1] < .09 and q[-1] - q[0] < .55
                    for q in self.history.values())
                and 0 <= now - max(self.last.values()) <= now - min(self.last.values()) <= 200000000)


class Sequencer(Node):
    def __init__(self, **kwargs):
        kwargs.setdefault("namespace", "/hexapod_sim")
        super().__init__("mission_sequence", **kwargs)
        self.enabled = self.declare_parameter("start_sequence", False).value
        self.phase1 = self.declare_parameter("phase1", True).value
        self.modes = sequence(self.phase1, self.declare_parameter("home_before_dock", False).value,
                              self.declare_parameter("stop_after", "").value)
        check_endpoints(self, [MODE, HOLD, "cmd_vel", "grasp_hexapod/remote_cmd", "grasp_hexapod/bt_state",
                               *(leg + "_pos" for leg in LEGS)], [SWITCH, CONTROLLER, *BOARDS])
        self.feedback = Feedback()
        self.mode = None
        for leg in LEGS:
            self.create_subscription(JointState, leg + "_pos",
                                     lambda msg, key=leg: self.feedback.accept(
                                         key, msg, self.now(), time.monotonic()), 2)
        self.create_subscription(ModeStatus, MODE, self.status, 5)
        self.client = self.create_client(SwitchMode, SWITCH)
        self.params = {name: self.create_client(GetParameters, name) for name in (CONTROLLER, *BOARDS)}
        self.hold = self.create_publisher(String, HOLD, 5)

    def now(self):
        return self.get_clock().now().nanoseconds

    def status(self, msg):
        self.mode = msg

    def wait(self, ready, seconds, what):
        deadline = time.monotonic() + seconds
        while not ready():
            if not rclpy.ok() or time.monotonic() >= deadline:
                raise RuntimeError("timeout waiting for " + what)
            rclpy.spin_once(self, timeout_sec=.025)

    def ready(self):
        return (self.client.service_is_ready() and all(c.service_is_ready() for c in self.params.values())
                and self.feedback.ready(self.now(), time.monotonic())
                and self.mode is not None and 0 <= self.now() - stamp(self.mode) <= 1500000000)

    def exclusive(self):
        if (self.mode.status in ("running", "paused") or self.count_publishers(MODE) != 1
                or self.count_publishers(HOLD) > 1 or any(self.count_publishers(t) for t in
                    ("cmd_vel", "grasp_hexapod/remote_cmd", "grasp_hexapod/bt_state"))):
            raise RuntimeError("controller busy or competing command source present")

    def preflight(self):
        self.wait(self.ready, 20., "six legs, mode heartbeat and services")
        self.exclusive()
        checks = {name: {"backend": "mock", "enable_hardware": False} for name in BOARDS}
        required = {"visual_guidance_enabled": True, "tag_guidance_enabled": True}
        if self.phase1:
            required.update(enable_sim_climb=False, enable_sim_dock=False)
        if "climb" in self.modes:
            required.update(enable_sim_climb=True, require_climb_monitor=True)
        if "dock" in self.modes:
            required.update(enable_sim_dock=True)
        checks[CONTROLLER] = required
        for name, values in checks.items():
            future = self.params[name].call_async(GetParameters.Request(names=list(values)))
            self.wait(future.done, 5., name)
            actual = future.result().values
            if len(actual) != len(values):
                raise RuntimeError("missing parameters from " + name)
            for (key, want), value in zip(values.items(), actual):
                text = isinstance(want, str)
                kind = ParameterType.PARAMETER_STRING if text else ParameterType.PARAMETER_BOOL
                if value.type != kind or (value.string_value if text else value.bool_value) != want:
                    raise RuntimeError(f"unsafe configuration {name} {key} requires {want}")

    def run(self):
        if not self.enabled:
            self.get_logger().info("No sequence requested")
            return
        self.preflight()
        for mode in self.modes:
            self.wait(lambda: self.ready() and self.mode.status not in ("running", "paused"),
                      3., "idle controller and feedback")
            self.exclusive()
            self.get_logger().info("starting " + mode)
            future = self.client.call_async(SwitchMode.Request(target_mode=mode))
            try:
                self.wait(future.done, 300., mode)
                reply = future.result()
            except (Exception, KeyboardInterrupt):
                if rclpy.ok():
                    self.hold.publish(String(data="ABORT"))
                raise
            if not reply.success:
                raise RuntimeError(f"{mode} failed: {reply.message}")
            self.get_logger().info(f"{mode} succeeded: {reply.message}")


def main():
    rclpy.init()
    node = Sequencer()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
