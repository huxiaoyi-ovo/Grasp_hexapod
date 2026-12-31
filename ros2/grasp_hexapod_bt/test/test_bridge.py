import time

import pytest
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.exceptions import InvalidParameterTypeException
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.task import Future
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from grasp_hexapod_msgs.msg import (
    BtStateArray, EncoderState, RemoteCmd, SensorHealth, SensorHealthArray,
)
from grasp_hexapod_msgs.srv import SwitchMode
from grasp_hexapod_bt.bt_monitor import render_full, snapshot_from_msg
from grasp_hexapod_bt.run_real_bt import (
    COMMAND, ENCODER, HEALTH, HOLD, POSE, REMOTE, STATE, STATUS, SWITCH, Runner, check_namespace,
)


@pytest.fixture(autouse=True)
def ros():
    rclpy.init(args=[])
    yield
    rclpy.shutdown()


def health():
    return SensorHealthArray(sensors=[
        SensorHealth(name=name, online=True, fresh=True)
        for name in ("imu", "gps", "rtk", "servo", "mono")
    ])


def good_fix():
    fix = NavSatFix(position_covariance_type=NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN)
    fix.status.status = 0
    fix.position_covariance = [.01, 0., 0., 0., .01, 0., 0., 0., .01]
    return fix


class Harness:
    def __init__(self, server=True, **params):
        ns = "/hexapod_sim/bridge"
        self.node = rclpy.create_node("peer", namespace=ns)
        overrides = [Parameter(k, value=v) for k, v in params.items()]
        self.runner = Runner(namespace=ns, parameter_overrides=overrides)
        self.ctx = self.runner.ctx
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.runner)
        self.modes, self.reports, self.holds, self.states = [], [], [], []
        self.delay = None
        self.server = server
        if server:
            self.start_service()
        self.node.create_subscription(String, STATUS, lambda m: self.reports.append(m.data), 20)
        self.node.create_subscription(String, HOLD, lambda m: self.holds.append(m.data), 20)
        self.node.create_subscription(BtStateArray, STATE, self.states.append, 10)
        self.cmd = self.node.create_publisher(String, COMMAND, 20)
        self.remote = self.node.create_publisher(RemoteCmd, REMOTE, 10)
        self.messages = {HEALTH: health(), ENCODER: EncoderState(landed=True, angle=135.),
                         "fix": good_fix()}
        self.pubs = {k: self.node.create_publisher(type(v), k, 2) for k, v in self.messages.items()}
        self.node.create_timer(.05, self.feed)

    def start_service(self):
        self.node.create_service(SwitchMode, SWITCH, self.action, callback_group=ReentrantCallbackGroup())

    def close(self):
        self.executor.shutdown()
        self.runner.destroy_node()
        self.node.destroy_node()

    def feed(self):
        for key, msg in self.messages.items():
            msg.header.stamp = self.node.get_clock().now().to_msg()
            self.pubs[key].publish(msg)

    async def action(self, request, response):
        self.modes.append(request.target_mode)
        if self.delay is not None:
            await self.delay
        response.success = True
        return response

    def send(self, command):
        self.cmd.publish(String(data="CMD,HEX," + command + ",NOW"))

    def wait(self, check, seconds=4.):
        end = time.monotonic() + seconds
        while not check():
            assert time.monotonic() < end, (self.modes, self.reports, self.holds[-3:],
                                            self.states[-1].active_phase if self.states else "")
            self.executor.spin_once(timeout_sec=.02)

    def spin(self, duration=.15):
        end = time.monotonic() + duration
        self.wait(lambda: time.monotonic() >= end)

    def ready(self):
        self.wait(lambda: (not self.server or self.ctx.client.service_is_ready()) and self.ctx.rtk_covariance_ok()
                  and self.ctx.is_landing_confirmed() and self.states and self.cmd.get_subscription_count()
                  and self.ctx.hold.get_subscription_count() and self.ctx.status.get_subscription_count())


@pytest.fixture
def harness():
    live = []

    def make(**params):
        peer = Harness(**params)
        live.append(peer)
        peer.ready()
        return peer

    yield make
    for peer in live:
        peer.close()


def test_two_tasks_and_stage_order(harness):
    h = harness(enable_tasks=True)
    h.cmd.publish(String(data="CMD,OTHER,RELEASE"))
    h.send("DEPLOY")
    h.send("HOME")
    h.spin()
    assert h.modes == h.holds == h.reports == []
    for task in ("RELEASE", "RECOVER"):
        size = len(h.modes)
        h.send(task)
        h.send(task)
        h.send("DEPLOY")
        h.send("HOIST_DONE")
        h.send("HOME")
        h.wait(lambda: h.ctx.expected == "DEPLOY")
        h.spin()
        assert h.modes[size:] == ["home"]
        h.send("DEPLOY")
        h.wait(lambda: h.ctx.expected == "HOIST_DONE")
        h.send("HOME")
        h.send("HOIST_DONE")
        h.wait(lambda: h.ctx.expected == "HOME")
        h.spin()
        assert h.ctx.busy
        h.send("HOME")
        h.wait(lambda: not h.ctx.busy and h.states[-1].mission_status == "DONE")
        h.spin()
        assert "任务结果=DONE" in render_full(snapshot_from_msg(h.states[-1]))
    assert h.modes == ["home", "release", "home", "home", "spin_search", "approach",
                       "climb", "home", "dock", "home"]
    assert h.reports == [f"STA,HEX,{event},0.00,0.00" for event in
                         ("RELEASED", "RESET_DONE", "DONE", "LANDED", "CLAMPED", "RESET_DONE", "DONE")]


def test_abort_during_pause_discards_old_reply(harness):
    h = harness(enable_tasks=True)
    h.delay = Future(executor=h.executor)
    h.send("RECOVER")
    h.wait(lambda: h.modes == ["home"])
    h.send("PAUSE")
    h.wait(lambda: "PAUSE" in h.holds)
    h.send("ABORT")
    h.wait(lambda: "ABORT" in h.holds and h.reports and h.states[-1].mission_status == "FAILED")
    h.send("RELEASE")
    h.spin()
    assert h.modes == ["home"]
    h.delay.set_result(True)
    h.delay = None
    h.wait(lambda: h.ctx.cancelled is None)
    h.spin()
    assert not h.ctx.busy and h.ctx.expected is None
    h.send("RELEASE")
    h.wait(lambda: h.ctx.expected == "DEPLOY")
    assert h.modes == ["home", "home"]
    h.remote.publish(RemoteCmd(reset_edge=True))
    h.wait(lambda: len(h.reports) == 2)
    assert h.reports == ["STA,HEX,FAILED,0.00,0.00"] * 2


def test_watchdog_cancels_server(harness):
    h = harness(**{"enable_tasks": True, "mode_timeouts.home": .25})
    h.delay = Future(executor=h.executor)
    h.send("RECOVER")
    h.wait(lambda: h.modes == ["home"])
    h.send("PAUSE")
    h.spin(.6)
    assert h.reports == [] and h.holds[-1] == "PAUSE"
    h.send("RESUME")
    h.wait(lambda: "RESUME" in h.holds and "ABORT" in h.holds and h.reports)
    h.delay.set_result(True)
    h.wait(lambda: h.ctx.cancelled is None)
    assert h.reports == ["STA,HEX,FAILED,0.00,0.00"]


def test_remote_command_is_edge_triggered(harness):
    h = harness(enable_tasks=True, remote_test=True)
    h.send("RELEASE")
    h.remote.publish(RemoteCmd(mode="home"))
    h.wait(lambda: h.modes and not h.ctx.busy)
    h.remote.publish(RemoteCmd(mode="home"))
    h.spin()
    assert h.modes == ["home"]
    h.remote.publish(RemoteCmd(mode="release"))
    h.wait(lambda: h.modes == ["home", "release"])


def test_disabled_and_idle(harness):
    h = harness()
    h.messages.clear()
    h.send("RECOVER")
    h.send("PAUSE")
    h.send("ABORT")
    h.remote.publish(RemoteCmd(mode="home"))
    h.spin(1.2)
    assert not h.ctx.busy
    assert h.modes == h.reports == h.holds == []


def test_invalid_and_stale_frames(harness):
    h = harness(enable_tasks=True)
    ctx = h.ctx

    def valid():
        return all(v["fresh"] and v["online"] for v in ctx.sensor_health().values())

    def put(key, msg):
        msg.header.stamp = h.node.get_clock().now().to_msg()
        ctx.cache(key, msg)

    ctx.samples.clear()
    assert not valid() and not ctx.rtk_covariance_ok()
    put(HEALTH, health())
    assert not valid()
    for enc in (EncoderState(angle=float("nan")), EncoderState(reason="串口无数据"),
                EncoderState(landed=True, angle=30.)):
        put(ENCODER, enc)
        assert not valid() and not ctx.is_landing_confirmed()
    put(ENCODER, EncoderState(landed=True, angle=120.))
    assert valid()
    partial = health()
    partial.sensors = partial.sensors[:1]
    put(HEALTH, partial)
    assert not valid()
    put(HEALTH, SensorHealthArray())
    assert not valid()
    bad = health()
    bad.sensors[0].age_s = 5.
    put(HEALTH, bad)
    assert not valid()
    put(HEALTH, health())
    ctx.samples[HEALTH][0].header.stamp.sec -= 3
    assert not valid()
    for bad in (float("nan"), -.1, 1., 0.):
        fix = good_fix()
        fix.position_covariance[4] = bad
        put("fix", fix)
        assert not ctx.rtk_covariance_ok()
    fix = good_fix()
    fix.status.status = -1
    put("fix", fix)
    assert not ctx.rtk_covariance_ok()
    fix = good_fix()
    fix.position_covariance_type = 0
    put("fix", fix)
    assert not ctx.rtk_covariance_ok()
    put(HEALTH, health())
    put("fix", good_fix())
    assert ctx.rtk_covariance_ok() and valid()
    for key, (msg, stamp) in ctx.samples.items():
        ctx.samples[key] = msg, stamp - 3.
    assert not valid() and not ctx.is_landing_confirmed() and not ctx.rtk_covariance_ok()


@pytest.mark.parametrize("name", [HOLD, STATE, SWITCH, COMMAND, STATUS, REMOTE, HEALTH, ENCODER, POSE, "cmd_vel", "fix"])
def test_remap_fails_closed(name):
    node = rclpy.create_node("check", namespace="/hexapod_sim/one", cli_args=[
        "--ros-args", "-r", name + ":=/hexapod_sim/two/leak"])
    with pytest.raises(ValueError, match="hexapod_sim"):
        check_namespace(node)
    node.destroy_node()


def test_health_subset_and_position_report(harness):
    h = harness(enable_tasks=True, required_sensors=["imu"], x=3., y=4.)
    subset = health()
    subset.sensors = subset.sensors[:1]
    subset.header.stamp = h.node.get_clock().now().to_msg()
    h.ctx.cache(HEALTH, subset)
    assert all(v["fresh"] for v in h.ctx.sensor_health().values())
    pose = PoseStamped()
    pose.header.stamp = h.node.get_clock().now().to_msg()
    pose.header.frame_id = "pv_map"
    pose.pose.position.x, pose.pose.position.y = 1.234, -5.672
    h.ctx.cache(POSE, pose)
    h.ctx.report_status("LANDED")
    pose.header.frame_id = "camera"
    h.ctx.report_status("RELEASED")
    pose.header.frame_id = "pv_map"
    pose.header.stamp.sec -= 3
    h.ctx.report_status("DONE")
    h.wait(lambda: len(h.reports) == 3)
    assert h.reports == ["STA,HEX,LANDED,1.23,-5.67", "STA,HEX,RELEASED,3.00,4.00",
                         "STA,HEX,DONE,3.00,4.00"]


@pytest.mark.parametrize("names", [[], ["imu", "imu"], ["encoder"], [""]])
def test_invalid_required_sensors(names):
    param = Parameter("required_sensors", type_=Parameter.Type.STRING_ARRAY, value=names)
    with pytest.raises((ValueError, InvalidParameterTypeException), match="required_sensors"):
        Runner(parameter_overrides=[param])


def test_early_command_waits_for_discovery(harness):
    h = harness(server=False, enable_tasks=True, service_wait_s=1.)
    h.send("RECOVER")
    h.wait(lambda: "等待 switch_mode" in h.states[-1].active_feedback)
    h.send("PAUSE")
    h.spin(1.15)
    assert not h.holds and not h.reports
    h.start_service()
    h.wait(h.ctx.client.service_is_ready)
    assert not h.modes
    h.send("RESUME")
    h.wait(lambda: h.ctx.expected == "DEPLOY")
    assert h.modes == ["home"]
    assert not h.holds and not h.reports


def test_discovery_timeout_and_early_abort(harness):
    h = harness(server=False, enable_tasks=True, service_wait_s=.4)
    h.send("RECOVER")
    h.wait(lambda: "等待 switch_mode" in h.states[-1].active_feedback)
    h.send("ABORT")
    h.wait(lambda: h.reports and not h.ctx.busy)
    assert h.reports == ["STA,HEX,FAILED,0.00,0.00"]
    h.send("RELEASE")
    h.wait(lambda: len(h.reports) == 2 and any("switch_mode 服务超时" in n.feedback
                                             for n in h.states[-1].nodes))
    assert not h.modes and not h.holds


@pytest.mark.parametrize("busy,sent", [(False, True), (True, False), (True, True)])
def test_exit_cancels_only_own_task(harness, busy, sent):
    from grasp_hexapod_bt.run_real_bt import cancel_on_exit

    h = harness(enable_tasks=True)
    h.executor.remove_node(h.runner)
    h.ctx.busy, h.ctx.sent_request = busy, sent
    assert h.runner.context.ok()
    cancel_on_exit(h.runner)
    if busy and sent:
        h.wait(lambda: "ABORT" in h.holds)
    h.spin()
    assert h.holds == (["ABORT"] if busy and sent else [])


def test_exit_skips_closed_context():
    from types import SimpleNamespace
    from grasp_hexapod_bt.run_real_bt import cancel_on_exit

    node = SimpleNamespace(context=SimpleNamespace(ok=lambda: False),
                           ctx=SimpleNamespace(busy=True, cancel=lambda: pytest.fail("closed context")))
    cancel_on_exit(node)
