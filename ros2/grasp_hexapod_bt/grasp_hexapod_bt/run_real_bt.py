"""Nonblocking ROS 2 mission bridge. All callbacks share the default callback group."""

import math
import time

from grasp_hexapod_runtime.runner import run_node
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from grasp_hexapod_msgs.msg import (
    BtNodeState, BtStateArray, EncoderState, RemoteCmd, SensorHealthArray,
)
from grasp_hexapod_msgs.srv import SwitchMode

from . import hexapod_bt as bt
from .remote_control import MAX_AGE, REMOTE, velocity


SWITCH = "grasp_hexapod/switch_mode"
HOLD = "grasp_hexapod/hold_motion"
STATE = "grasp_hexapod/bt_state"
HEALTH = "grasp_hexapod/sensor_health"
ENCODER = "grasp_hexapod/encoder_state"
CMD_VEL = "cmd_vel"
POSE = "grasp_hexapod/navigation/base_pose"
REQUIRED = ["imu", "gps", "rtk", "servo", "mono"]
COMMAND = "lora/command"
STATUS = "lora/status"
TIMEOUTS = {"home": 180., "release": 120., "spin_search": 600.,
            "approach": 900., "climb": 1800., "dock": 900.}


def check_namespace(node):
    prefix = node.get_namespace() + "/"
    names = [node.resolve_topic_name(name) for name in
             (HOLD, STATE, HEALTH, ENCODER, REMOTE, COMMAND, STATUS, POSE, CMD_VEL, "fix")]
    names.append(node.resolve_service_name(SWITCH))
    if len(set(names)) != len(names) or not prefix.startswith("/hexapod_sim/") or any(not n.startswith(prefix) for n in names):
        raise ValueError("all BT endpoints must remain in the current /hexapod_sim namespace")


class RosBridgeContext(bt.BridgeContext):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.enabled = node.declare_parameter("enable_tasks", False).value
        self.remote_test = node.declare_parameter("remote_test", False).value
        self.service_timeout = node.positive("service_wait_s", 5.)
        self.discovery_time = None
        self.sent_request = False
        self.last_cancel = None
        self.dt = 0.
        self.max_age = node.positive("max_input_age_s", 1.)
        names = node.declare_parameter("required_sensors", REQUIRED).value
        self.required = set(names)
        if (not names or len(names) != len(self.required) or "encoder" in self.required
                or any(not s or s.strip() != s for s in names)):
            raise ValueError("required_sensors must contain unique names excluding encoder")
        self.max_cov = node.positive("rtk_max_covariance", .04)
        self.timeouts = {key: node.positive("mode_timeouts." + key, seconds)
                         for key, seconds in TIMEOUTS.items()}
        self.x = node.declare_parameter("x", 0.).value
        self.y = node.declare_parameter("y", 0.).value
        self.client = node.create_client(SwitchMode, SWITCH)
        self.hold = node.create_publisher(String, HOLD, 10)
        self.status = node.create_publisher(String, STATUS, 10)
        self.samples = {}
        for key, msg_type in ((HEALTH, SensorHealthArray), (ENCODER, EncoderState),
                              ("fix", NavSatFix), (POSE, PoseStamped)):
            node.create_subscription(msg_type, key, lambda msg, key=key: self.cache(key, msg),
                                     qos_profile_sensor_data)
        node.create_subscription(String, COMMAND, self.on_lora_command, 20)
        node.create_subscription(RemoteCmd, REMOTE, self.on_remote_cmd, 10)
        self.pending = self.cancelled = None
        self.paused = self.holding = self.abort = False
        self.remote = "idle"
        self.next_remote = None
        self.remote_at = 0.
        self.home_released = False
        self.speed = Twist()
        self.velocity_pub = (node.create_publisher(Twist, CMD_VEL, 1)
                             if self.enabled and self.remote_test else None)
        self.walking = False
        self.reset_edge = False
        self.task = self.expected = self.event = None
        self.busy = False

    def cache(self, key, msg):
        self.samples[key] = msg, time.monotonic()

    def recent(self, key):
        if key not in self.samples:
            return None
        msg, received = self.samples[key]
        stamp = msg.header.stamp
        if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000:
            return None
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - ns) * 1e-9
        if ns <= 0 or not 0. <= age <= self.max_age or time.monotonic() - received > self.max_age:
            return None
        return msg

    def encoder(self):
        enc = self.recent(ENCODER)
        if enc is None or not math.isfinite(enc.angle):
            return None
        reason = enc.reason.lower().replace("_", " ")
        if any(s in reason for s in ("无数据", "无有效", "no data", "timeout", "超时", "离线")):
            return None
        if enc.landed != (90. <= enc.angle <= 180.):
            return None
        return enc

    def sensor_health(self):
        array = self.recent(HEALTH)
        report = {}
        if array is None or not array.sensors:
            return {"sensor_health": dict(online=False, fresh=False, reason="缺失、过期或空报告")}
        for item in array.sensors:
            name = item.name.strip()
            if not name or name in report or name == "encoder":
                return {"sensor_health": dict(online=False, fresh=False, reason="无效传感器条目")}
            fresh = item.fresh and math.isfinite(item.age_s) and 0. <= item.age_s <= self.max_age
            report[name] = dict(online=item.online, fresh=fresh, reason=item.reason)
        for missing in self.required.difference(report):
            report[missing] = dict(online=False, fresh=False, reason="缺少健康报告")
        valid = self.encoder() is not None
        report["encoder"] = dict(online=valid, fresh=valid, reason="" if valid else "编码器无有效帧")
        return report

    def is_landing_confirmed(self):
        enc = self.encoder()
        return enc is not None and enc.landed

    def rtk_covariance_ok(self):
        fix = self.recent("fix")
        if (fix is None or fix.status.status not in (0, 1, 2)
                or fix.position_covariance_type not in (1, 2, 3)
                or not -90. <= fix.latitude <= 90. or not -180. <= fix.longitude <= 180.
                or not math.isfinite(fix.altitude)):
            return False
        cov = fix.position_covariance
        return (all(math.isfinite(v) for v in cov)
                and all(0. < cov[i] <= self.max_cov for i in (0, 4, 8)))

    def on_remote_cmd(self, msg):
        if not self.enabled:
            return
        reset = msg.reset_edge and not self.reset_edge
        self.reset_edge = msg.reset_edge
        if reset:
            self.request_abort()
        if not self.remote_test:
            return
        self.remote_at = time.monotonic()
        mode = msg.mode if msg.mode in bt.REMOTE_MODES else "idle"
        if self.reset_edge or not all(math.isfinite(v) for v in (msg.vx, msg.vy, msg.vyaw)):
            mode = "idle"
        elif mode == "walk":
            vx, vy, yaw = velocity(msg.vx, msg.vy, msg.vyaw)
            self.speed.linear.x, self.speed.linear.y, self.speed.angular.z = vx, vy, yaw
            if not any((vx, vy, yaw)):
                mode = "idle"
        if self.node.count_publishers(CMD_VEL) > 1:
            mode = "idle"
        if mode == self.remote:
            return
        # LB is a one-shot request. Releasing it must not interrupt home.
        if (self.remote == "home" and mode == "idle" and not self.reset_edge
                and (self.busy or self.next_remote == "home")):
            self.home_released = True
            return
        self.home_released = False
        if self.busy and not self.abort:
            self.request_abort()
        self.next_remote = mode if mode != "idle" else None
        self.remote = mode

    def remote_watchdog(self):
        if self.velocity_pub is None:
            return
        if (self.node.count_publishers(CMD_VEL) > 1 or
                (self.remote in ("walk", "climb", "dock")
                 and time.monotonic() - self.remote_at > MAX_AGE)):
            self.next_remote = None
            if self.busy and not self.abort:
                self.request_abort()
            self.remote = "idle"

    def drive(self, walking):
        if walking or self.walking:
            self.velocity_pub.publish(self.speed if walking else Twist())
        self.walking = walking

    def read_remote_cmd(self):
        return {"mode": self.remote}

    def on_lora_command(self, msg):
        if not self.enabled:
            return
        fields = msg.data.strip().split(",")
        if len(fields) < 3 or fields[:2] != ["CMD", "HEX"]:
            return
        op = fields[2].upper()
        if op == "ABORT":
            self.request_abort()
        elif op == "PAUSE":
            self.paused = True
            if self.busy:
                self.hold_motion("paused")
        elif op == "RESUME":
            self.paused = False  # Release only after every guard passes.
        elif not self.remote_test and not self.abort and self.cancelled is None:
            if op in ("DEPLOY", "HOIST_DONE", "HOME"):
                if op == self.expected and not self.paused and not self.holding:
                    self.event = op
            elif not self.busy:
                self.task = op.lower()
                self.busy = True

    def receive_task_command(self):
        task, self.task = self.task, None
        return task

    def consume(self, op):
        self.expected = op
        if self.event != op:
            return False
        self.expected = self.event = None
        return True

    def wait_deployment(self, dt):
        return self.consume("DEPLOY")

    def wait_winch_hoisted(self, dt):
        return self.consume("HOIST_DONE")

    def wait_home_cmd(self, dt):
        return self.consume("HOME")

    def report_status(self, status, dt=0.):
        super().report_status(status, dt)
        x, y = self.x, self.y
        pose = self.recent(POSE)
        if pose is not None and pose.header.frame_id == "pv_map":
            point = pose.pose.position
            if math.isfinite(point.x) and math.isfinite(point.y):
                x, y = point.x, point.y
        self.status.publish(String(data=f"STA,HEX,{status},{x:.2f},{y:.2f}"))

    def is_paused(self):
        return self.paused

    def hold_motion(self, reason):
        self.blocked = True
        self.drive(False)
        if not self.sent_request:
            return
        self.holding = True
        self.hold.publish(String(data="PAUSE"))

    def request_abort(self):
        self.next_remote = None
        if self.busy:
            self.abort = True
            self.cancel()

    def cancel(self):
        self.drive(False)
        if not self.sent_request:
            return
        # SwitchMode responds only at termination. Cancelling its local Future
        # cannot stop a server. Keep the old future solely for the terminal ACK.
        # A second ABORT after walk has stopped would disarm the idle controller.
        # Retry only while the action is still outstanding, allowing for DDS skew.
        now = time.monotonic()
        if self.last_cancel is not None and (self.cancelled is None or
                self.cancelled.done() or now - self.last_cancel < .15):
            return
        self.last_cancel = now
        self.hold.publish(String(data="ABORT"))
        self.holding = False
        if self.pending is not None:
            self.cancelled, self.pending = self.pending, None

    def poll_abort_command(self):
        abort, self.abort = self.abort, False
        return abort

    def mode_timeout(self, mode):
        return self.timeouts.get(mode)

    def switch_mode(self, target):
        if self.pending is None:
            if not self.enabled:
                return "FAILED", "tasks disabled"
            if not self.client.service_is_ready():
                # Accumulate only active BT ticks, including for continuous walk.
                self.discovery_time = 0. if self.discovery_time is None else self.discovery_time + self.dt
                if self.discovery_time >= self.service_timeout:
                    return "FAILED", f"等待 switch_mode 服务超时 ({self.service_timeout:g}s)"
                return "RUNNING", "等待 switch_mode 服务就绪"
            self.discovery_time = None
            if self.remote_test and target == "walk":
                self.drive(True)
            self.pending = self.client.call_async(SwitchMode.Request(target_mode=target))
            self.sent_request = True
            return "RUNNING", ""
        if not self.pending.done():
            if self.remote_test and target == "walk":
                self.drive(True)
            return "RUNNING", ""
        future, self.pending = self.pending, None
        if future.exception() is not None:
            return "FAILED", str(future.exception())
        response = future.result()
        return ("SUCCESS" if response.success else "FAILED"), response.message


class Runner(Node):
    def __init__(self, **kwargs):
        kwargs.setdefault("namespace", "/hexapod_sim")
        super().__init__("run_real_bt", **kwargs)
        check_namespace(self)
        self.ctx = RosBridgeContext(self)
        self.states = self.create_publisher(BtStateArray, STATE, 5)
        self.tree = None
        self.last_snapshot = self.last_tick = 0.
        self.last_key = None
        self.create_timer(1. / 30., self.step, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def positive(self, key, default):
        value = self.declare_parameter(key, default).value
        if not math.isfinite(value) or value <= 0.:
            raise ValueError(key + " must be positive")
        return value

    def step(self):
        now = time.monotonic()
        ctx = self.ctx
        ctx.remote_watchdog()
        if ctx.cancelled is not None and not ctx.busy:
            if not ctx.cancelled.done():
                # ABORT can arrive before a request sent over another DDS endpoint.
                ctx.cancel()
                self.snapshot(now)
                return
            ctx.cancelled = None
        if not ctx.busy and ctx.next_remote:
            ctx.next_remote = None
            ctx.busy = True
        if not ctx.busy:
            if self.tree is None:
                self.new_tree()
            self.snapshot(now)
            return
        if self.tree is None or self.tree.status != bt.Status.RUNNING:
            self.new_tree()
        ctx.blocked = False
        dt = now - self.last_tick if self.last_tick else 0.
        self.last_tick = now
        ctx.dt = dt
        state = bt.tick(self.tree, dt)
        terminal = state != bt.Status.RUNNING
        if terminal and (ctx.pending is not None or ctx.status_log[-1:] == ["FAILED"]
                         or state == bt.Status.FAILURE):
            ctx.cancel()
        elif ctx.holding and not ctx.blocked:
            ctx.hold.publish(String(data="RESUME"))
            ctx.holding = False
        self.snapshot(now)
        if terminal:
            ctx.drive(False)
            if ctx.home_released and ctx.remote == "home":
                ctx.remote = "idle"
            ctx.busy = ctx.paused = False
            ctx.task = ctx.expected = ctx.event = ctx.mission_mode = None
            ctx.samples.clear()

    def new_tree(self):
        self.ctx.status_log.clear()
        self.ctx.sent_request = False
        self.ctx.last_cancel = None
        self.ctx.discovery_time = None
        builder = bt.build_remote_test_tree if self.ctx.remote_test else bt.build_hexapod_tree
        self.tree = builder(self.ctx)
        self.last_tick = 0.

    def snapshot(self, now):
        label = "遥控测试链" if self.ctx.remote_test else "主链"
        mission = self.ctx.status_log[-1] if self.ctx.status_log else ""
        snap = bt.snapshot_tree(self.tree, mission_status=mission, tree_name=label)
        key = snap["root_status"], mission, snap["active_phase"]
        if key == self.last_key and now - self.last_snapshot < .2:
            return
        nodes = [BtNodeState(**item) for item in snap.pop("nodes")]
        msg = BtStateArray(nodes=nodes, **snap)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.states.publish(msg)
        self.last_snapshot, self.last_key = now, key


def cancel_on_exit(node):
    if node.context.ok() and node.ctx.busy:
        node.ctx.cancel()


def main():
    run_node(Runner, before_destroy=cancel_on_exit)
