"""ROS owns command decisions. HTTP workers submit bounded, short-lived requests."""
from collections import deque
from contextlib import ExitStack
from concurrent.futures import Future
import json
import math
from queue import Empty, Full, Queue
import threading
import time

from geometry_msgs.msg import Twist
from grasp_hexapod_bringup.common import MODE, SWITCH, HOLD, check_endpoints
from grasp_hexapod_msgs.msg import BtStateArray, EncoderState, ModeStatus, RemoteCmd, SensorHealthArray
from grasp_hexapod_msgs.srv import GripperAct, SimInject, SwitchMode
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from grasp_hexapod_runtime.runner import node_session
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Joy, NavSatFix
from std_msgs.msg import String

from .http import Server
from .media import Media

BT = "grasp_hexapod/bt_state"
SIM = "grasp_hexapod/sim_state"
INJECT = "grasp_hexapod/sim_inject"
HEALTH = "grasp_hexapod/sensor_health"
GRIP = "grasp_hexapod/gripper_act"
REMOTE = "grasp_hexapod/remote_cmd"
ENCODER = "grasp_hexapod/encoder_state"
PARAMS = "run_real_bt/get_parameters"
CMD, STA = "lora/command", "lora/status"
CAMERAS = {"front": "camera/color/image_raw", "dock": "dock_camera/image_raw"}
FLAGS = ("landed", "encoder", "rtk_ok", "front", "dock", "can_lock")
PHASES = {"WaitDeployment": "DEPLOY", "WaitWinchHoisted": "HOIST_DONE", "WaitHomeCmd": "HOME"}


def finite(x):
    return round(x, 4) if math.isfinite(x) else None


def sim_state(raw):
    if len(raw) > 4096:
        return None
    try:
        obj = json.loads(raw)
        if (isinstance(obj, dict) and all(type(obj.get(k)) is bool for k in FLAGS)
                and all(type(obj.get(k)) is str for k in ("mode", "status", "message"))
                and type(obj.get("run")) is int and obj["run"] >= 0):
            return {name: obj[name] for name in (*FLAGS, "mode", "status", "message", "run")}
    except (ValueError, RecursionError):
        pass
    return None


class Dashboard(Node):
    def __init__(self, **kwargs):
        kwargs.setdefault("namespace", "/hexapod_sim")
        super().__init__("bt_dashboard", **kwargs)
        check_endpoints(self, (MODE, HOLD, BT, SIM, HEALTH, ENCODER, REMOTE, CMD, STA, "joy",
                               "fix", "cmd_vel", *CAMERAS.values()), (SWITCH, GRIP, INJECT, PARAMS))
        self.enabled = self.declare_parameter("enable_controls", False).value
        self.port = self.declare_parameter("port", 8080).value
        if not 1 <= self.port <= 65535:
            raise ValueError("port outside 1..65535")
        self.queue = Queue(maxsize=16)
        self.events = deque(maxlen=100)
        self.samples, self.active, self.results = {}, {}, {}
        self.media = Media()
        self.image = self.media.image
        self.frame = {}
        self.last_frame = self.last_probe = self.params_at = self.claim = 0.
        self.joy_at = self.zero_at = self.aborting = 0.
        self.joy_active = False
        self.velocity = self.probe = None
        self.profile = None
        self.owner = None
        if self.enabled:
            self.command = self.create_publisher(String, CMD, 5)
            self.hold = self.create_publisher(String, HOLD, 5)
            self.joy = self.create_publisher(Joy, "joy", 1)
            self.clients_by_kind = {"mode": self.create_client(SwitchMode, SWITCH),
                             "grip": self.create_client(GripperAct, GRIP),
                             "sim": self.create_client(SimInject, INJECT)}
            self.params = self.create_client(GetParameters, PARAMS)
        for key, kind, callback in (
                (MODE, ModeStatus, self.on_mode), (BT, BtStateArray, self.on_bt),
                (SIM, String, self.on_sim), (HEALTH, SensorHealthArray, self.on_health),
                (REMOTE, RemoteCmd, self.on_remote), (ENCODER, EncoderState, self.on_encoder),
                ("fix", NavSatFix, self.on_fix), (CMD, String, self.on_cmd),
                (STA, String, lambda m: self.record("RX", m.data))):
            self.create_subscription(kind, key, callback, qos_profile_sensor_data if key in (
                "fix", ENCODER, HEALTH) else 10)
        for key, topic in CAMERAS.items():
            self.create_subscription(Image, topic, lambda msg, name=key: self.media.capture(name, msg),
                                     qos_profile_sensor_data)
        self.create_timer(.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def record(self, source, text):
        self.events.appendleft(dict(time=time.strftime("%H:%M:%S"), source=source, text=text[:320]))

    def cache(self, key, data, msg=None):
        age = 0.
        if msg is not None:
            stamp = msg.header.stamp
            age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) * 1.e-9
            if age < 0 or stamp.nanosec >= 10**9:
                age = math.inf
        self.samples[key] = (time.monotonic() - age, data)

    def read(self, name, ttl):
        at, data = self.samples.get(name, (0., {}))
        return dict(data, fresh=bool(data) and time.monotonic() - at < ttl)

    def on_sim(self, msg):
        self.cache("sim", sim_state(msg.data) or {})

    def on_mode(self, m):
        data = dict(mode=m.mode, status=m.status, message=m.message, run=m.run)
        if data != self.samples.get("mode", (None, None))[1]:
            self.record("模式", " ".join([m.mode, m.status, m.message]))
        self.cache("mode", data, m)

    def on_bt(self, m):
        self.cache("bt", dict(tree=m.tree_name, root=m.root_status, mission=m.mission_status,
                              phase=m.active_phase, feedback=m.active_feedback,
                              nodes=[dict(name=n.name, status=n.status, depth=n.depth,
                                          leaf=n.is_leaf, feedback=n.feedback) for n in m.nodes]), m)

    def on_cmd(self, m):
        self.record("TX", m.data)
        if m.data.split(",")[:3] in (["CMD", "HEX", "RECOVER"], ["CMD", "HEX", "RELEASE"]):
            self.claim = time.monotonic() + 1.

    def on_health(self, m):
        self.cache("health", dict(items=[dict(name=s.name, ok=s.online and s.fresh,
                                               age=finite(s.age_s), hz=finite(s.freq_hz),
                                               reason=s.reason) for s in m.sensors]), m)

    def on_remote(self, m):
        self.cache("remote", dict(mode=m.mode, vx=finite(m.vx), vy=finite(m.vy), yaw=finite(m.vyaw)))

    def on_encoder(self, m):
        self.cache("encoder", dict(angle=finite(m.angle), landed=m.landed, reason=m.reason), m)

    def on_fix(self, m):
        self.cache("fix", dict(cov=[finite(v) for v in m.position_covariance[::4]]), m)

    def probe_runner(self, now):
        if self.probe is not None:
            if self.probe.done():
                try:
                    values = self.probe.result().values
                    if len(values) == 2 and all(v.type == ParameterType.PARAMETER_BOOL for v in values):
                        self.profile = tuple(v.bool_value for v in values)
                        self.params_at = now
                except Exception:
                    self.profile = None
                self.probe = None
            elif now - self.last_probe > 2.:
                self.params.remove_pending_request(self.probe)
                self.probe = self.profile = None
        if self.probe is None and now - self.last_probe > 1. and self.params.service_is_ready():
            self.probe = self.params.call_async(GetParameters.Request(names=["enable_tasks", "remote_test"]))
            self.last_probe = now

    def endpoint(self, topic):
        endpoints = self.get_publishers_info_by_topic(topic)
        if len(endpoints) != 1:
            return None
        return bytes(endpoints[0].endpoint_gid)

    def remember(self, kind):
        # Pin stop authority to the DDS endpoints present at acceptance. Never
        # carry it across a node restart or a newer manual mode generation.
        self.owner = (kind, self.endpoint(SIM), self.endpoint(MODE), self.endpoint(BT),
                      self.read("mode", 1.6)["run"])

    def owns_current(self, mode, bt):
        if self.owner is None:
            return False
        kind, sim_id, mode_id, bt_id, run = self.owner
        if (not sim_id or not mode_id or self.endpoint(MODE) != mode_id or
                self.endpoint(SIM) not in (None, sim_id)):
            return False
        if kind == "mode":
            return ("mode" in self.active and mode.get("run") in (run, run + 1)
                    and (mode.get("run") == run or mode.get("mode") == self.active["mode"][0]))
        return (bt_id is not None and self.endpoint(BT) == bt_id and
                (self.joy_active or time.monotonic() < self.claim or bt.get("root") == "RUNNING"))

    def channels(self):
        # Controls are computed again at dispatch, never trusted from the browser.
        empty = dict(mode=False, grip=False, joy=False, sim=False, stop=False, lock=False, lora=[])
        if not self.enabled:
            return empty
        bt, sim, mode = self.read("bt", 1.), self.read("sim", .75), self.read("mode", 1.6)
        receiver = self.command.get_subscription_count() > 1
        mine = self.owns_current(mode, bt)
        if mine:
            empty["stop"] = bool(self.hold.get_subscription_count() if "mode" in self.active else receiver)
        if not sim["fresh"] or self.count_publishers(SIM) != 1:
            return empty
        now = time.monotonic()
        profile = self.profile if now - self.params_at < 3. else None
        main = bt.get("tree") == "主链"
        ready = (bt["fresh"] and mode["fresh"] and self.count_publishers(BT) == 1
                 and self.count_publishers(MODE) == 1 and profile is not None
                 and profile[1] == (not main))
        pending = "mode" in self.active or "grip" in self.active
        running = bt.get("root") == "RUNNING"
        manual = pending or mode.get("status") in ("running", "paused")
        idle = ready and not running and not manual and now >= self.claim
        empty["sim"] = self.clients_by_kind["sim"].service_is_ready() and "sim" not in self.active
        empty["lock"] = (empty["sim"] and sim.get("can_lock", False) and mode["fresh"]
                         and mode.get("run") == sim.get("run") and mode.get("mode") == "dock"
                         and mode.get("status") == "running" and mode.get("message") == "dock:aligned")
        empty["mode"] = idle and main and self.clients_by_kind["mode"].service_is_ready()
        empty["grip"] = idle and main and self.clients_by_kind["grip"].service_is_ready()
        if ready and profile[0] and not pending:
            if receiver and main:
                if idle:
                    empty["lora"] += ["RECOVER", "RELEASE"]
                if running:
                    empty["lora"] += ["PAUSE", "RESUME", "ABORT"]
                    op = PHASES.get(bt.get("phase"))
                    if op:
                        empty["lora"].append(op)
            if not main and bt.get("tree") == "遥控测试链":
                empty["joy"] = bool(self.joy.get_subscription_count() and self.count_publishers(REMOTE))
        if ready and running and receiver and not pending:
            empty["stop"] = True
        return empty

    def submit(self, kind, value):
        if not self.enabled:
            return 403, {"error": "当前为只读模式"}
        result = Future()
        try:
            self.queue.put_nowait((time.monotonic(), kind, value, result))
        except Full:
            return 503, {"error": "控制队列已满"}
        return result.result(timeout=.6)

    def publish_joy(self, data=None):
        msg = Joy()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.axes = list(map(float, data["axes"])) if data else [0.] * 4
        msg.buttons = data["buttons"] if data else [0] * 5
        self.joy.publish(msg)
        self.joy_active = bool(any(msg.axes) or any(msg.buttons))
        self.joy_at = time.monotonic()

    def dispatch(self, kind, value):
        ch = self.channels()
        allowed = value in ch["lora"] if kind == "lora" else ch[kind]
        if not allowed or (kind == "sim" and value == "lock" and not ch["lock"]):
            return 409, {"error": "状态过期、控制器占用或接口未就绪"}
        if kind == "joy":
            if not self.joy_active and (any(value["axes"]) or any(value["buttons"])):
                self.remember("joy")
                self.claim = time.monotonic() + .5
            self.publish_joy(value)
            return 202, {"accepted": True}
        if kind == "stop" or (kind == "lora" and value == "ABORT"):
            if self.joy_active:
                self.publish_joy()
            if "mode" in self.active:
                if self.active["mode"][1] is not None:
                    self.hold.publish(String(data="ABORT"))
                self.aborting = time.monotonic()
            elif self.command.get_subscription_count() > 1:
                self.command.publish(String(data="CMD,HEX,ABORT,NOW"))
            self.record("控制", "中止请求已发出")
        elif kind == "lora":
            if value in ("RECOVER", "RELEASE"):
                self.remember("lora")
                self.claim = time.monotonic() + 1.
            self.command.publish(String(data=f"CMD,HEX,{value},NOW"))
        else:
            if kind == "mode" and value == "walk":
                if self.count_publishers("cmd_vel"):
                    return 409, {"error": "已有速度发布者"}
                self.velocity = self.create_publisher(Twist, "cmd_vel", 1)
                future = None
            else:
                future = self.request(kind, value)
            if kind == "mode":
                self.remember(kind)
            self.active[kind] = (value, future, time.monotonic())
            self.record("请求", kind + " " + value)
        return 202, {"accepted": True, "kind": kind, "value": value}

    def request(self, kind, value):
        if kind == "mode":
            req = SwitchMode.Request(target_mode=value)
        elif kind == "grip":
            req = GripperAct.Request(action=value)
        else:
            req = SimInject.Request(action=value)
        return self.clients_by_kind[kind].call_async(req)

    def finish(self, kind, ok, message):
        value = self.active.pop(kind)[0]
        if kind == "mode":
            self.aborting = 0.
            self.owner = None
            if self.velocity is not None:
                self.destroy_publisher(self.velocity)
                self.velocity = None
        self.results[kind] = dict(value=value, ok=ok, message=message)
        self.record("结果", value + (" 成功 " if ok else " 失败 ") + message)

    def poll(self, now):
        for kind, (value, future, start) in tuple(self.active.items()):
            if future is not None and future.done():
                try:
                    reply = future.result()
                    self.finish(kind, reply.success, reply.message)
                except Exception as error:
                    self.finish(kind, False, str(error))
                continue
            if kind == "mode":
                if not self.owns_current(self.read("mode", 1.6), self.read("bt", 1.)):
                    if future is not None:
                        self.clients_by_kind[kind].remove_pending_request(future)
                    self.finish(kind, False, "控制器会话已变化")
                    continue
                if self.velocity is not None:
                    if future is None:
                        if self.aborting or now - start > 2. or not self.read("sim", .75)["fresh"]:
                            self.finish(kind, False, "已取消或速度订阅未就绪")
                            continue
                        if self.velocity.get_subscription_count():
                            self.velocity.publish(Twist())
                            self.active[kind] = (value, self.request(kind, value), start)
                    elif now - start < 10. and not self.aborting:
                        self.velocity.publish(Twist())
                if self.aborting and now - self.aborting > .15:
                    self.hold.publish(String(data="ABORT"))
                    self.aborting = now
            limit = {"mode": 300., "sim": 4., "grip": 10.}[kind]
            if now - start > limit:
                if kind == "mode":
                    self.hold.publish(String(data="ABORT"))
                self.clients_by_kind[kind].remove_pending_request(future)
                self.finish(kind, False, "终态回应超时")

    def tick(self):
        now = time.monotonic()
        if self.enabled:
            self.probe_runner(now)
            self.poll(now)
            if (self.owner and self.owner[0] != "mode" and now >= self.claim and not self.joy_active
                    and self.read("bt", 1.).get("root") != "RUNNING"):
                self.owner = None
            if self.joy_active and (now - self.joy_at > .15 or not self.read("sim", .75)["fresh"]):
                self.publish_joy()
            for _ in range(8):
                try:
                    sent, kind, value, result = self.queue.get_nowait()
                except Empty:
                    break
                if time.monotonic() - sent > (.1 if kind == "joy" else .4):
                    result.set_result((409, {"error": "指令已过期"}))
                else:
                    result.set_result(self.dispatch(kind, value))
        if now - self.last_frame >= .1:
            self.frame = dict(namespace=self.get_namespace(), enabled=self.enabled,
                              channels=self.channels(), sim=self.read("sim", .75), bt=self.read("bt", 1.),
                              mode=self.read("mode", 1.6), health=self.read("health", 1.),
                              encoder=self.read("encoder", .5), fix=self.read("fix", 1.),
                              remote=self.read("remote", .4), events=list(self.events),
                              pending={k: v[0] for k, v in self.active.items()}, results=self.results.copy(),
                              cameras={k: bool(self.image(k)) for k in CAMERAS}, system=self.media.system)
            self.last_frame = now

    def snapshot(self):
        return self.frame


def main():
    with node_session(Dashboard) as (node, spin), ExitStack() as cleanup:
        server = Server(node, node.port)
        cleanup.callback(server.server_close)
        http = threading.Thread(target=server.serve_forever, daemon=True)
        node.media.worker.start()
        cleanup.callback(node.media.worker.join, timeout=1.)
        cleanup.callback(node.media.stop.set)
        http.start()
        cleanup.callback(http.join, timeout=1.)
        cleanup.callback(server.shutdown)
        node.get_logger().info(f"http://{server.authority}/")
        spin()
