"""Test the semantic path without a physical joystick or a motion controller."""

import math

import pytest
import rclpy
from rclpy.task import Future
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from grasp_hexapod_msgs.msg import RemoteCmd
from grasp_hexapod_bt.remote_control import JoyBridge, RemoteMapper
from test_bridge import Harness


def joy(key=None, axes=None):
    msg = Joy(axes=axes or [0.] * 4, buttons=[int(i == key) for i in range(5)])
    return msg


def test_buttons_axis_bounds_and_rearm():
    mapper = RemoteMapper()
    now = 1000000000

    def send(msg):
        nonlocal now
        now += 10000000
        msg.header.stamp = Time(nanoseconds=now).to_msg()
        return mapper.map(msg, now)

    for i, field, mode in [(0, "enable_edge", "idle"), (1, "reset_edge", "idle"),
                           (2, "climb_edge", "climb"), (3, "dock_edge", "dock")]:
        pressed, held = send(joy(i)), send(joy(i))
        assert getattr(pressed, field) and not getattr(held, field)
        assert pressed.mode == held.mode == mode
        assert send(joy()).mode == "idle"
    assert send(joy(4)).mode == "home"
    cmd = send(joy(axes=[1., .8, 0., -1.]))
    assert cmd.mode == "walk" and cmd.vy < 0. < cmd.vx
    assert math.hypot(cmd.vx, cmd.vy) == pytest.approx(.2)
    assert cmd.vyaw == -.5
    assert send(joy(axes=[.09, 0., 0., -.05])).mode == "idle"
    assert send(joy(axes=[float("nan"), 0., 0., 0.])).mode == "idle"
    assert send(joy(2)).mode == "idle"
    send(joy())
    stale = joy(3)
    stale.header.stamp = Time(nanoseconds=now).to_msg()
    assert mapper.map(stale, now + 400000000).mode == "idle"
    assert mapper.map(joy(2), now).mode == "idle"
    assert send(joy()).mode == "idle"
    valid = joy(2)
    assert send(valid).mode == "climb"
    assert mapper.map(valid, now).mode == "idle"


@pytest.fixture
def setup():
    rclpy.init(args=[])
    h = Harness(enable_tasks=True, remote_test=True)
    h.ready()
    h.twists = []
    h.node.create_subscription(Twist, "cmd_vel", h.twists.append, 10)
    h.wait(lambda: h.ctx.velocity_pub.get_subscription_count())
    yield h
    h.close()
    rclpy.shutdown()


@pytest.mark.parametrize("mode", ["walk", "climb", "dock"])
def test_semantic_watchdog(setup, mode):
    h = setup
    h.delay = Future(executor=h.executor)
    h.remote.publish(RemoteCmd(mode=mode, vx=.3))
    h.wait(lambda: h.modes == [mode])
    h.wait(lambda: "ABORT" in h.holds)
    if mode == "walk":
        h.wait(lambda: h.twists and h.twists[-1] == Twist())
        assert any(abs(t.linear.x - .2) < 1e-6 for t in h.twists)
    h.delay.set_result(True)
    h.wait(lambda: not h.ctx.busy and h.ctx.cancelled is None)


def test_real_joy_bridge(setup):
    h = setup
    bridge = JoyBridge(namespace=h.node.get_namespace())
    h.executor.add_node(bridge)
    pub = h.node.create_publisher(Joy, "joy", 10)
    h.wait(lambda: pub.get_subscription_count() and bridge.pub.get_subscription_count())
    h.spin(.2)

    def send(msg):
        msg.header.stamp = h.node.get_clock().now().to_msg()
        pub.publish(msg)
        h.spin(.05)

    try:
        send(joy(4))
        send(joy())
        h.wait(lambda: h.modes == ["home"] and not h.ctx.busy)
        for i, mode in [(2, "climb"), (3, "dock"), (None, "walk")]:
            h.delay = Future(executor=h.executor)
            h.holds.clear()
            size = len(h.modes)
            for _ in range(7):
                send(joy(i, [-1., .5, 0., .8] if i is None else None))
            assert h.modes[size:] == [mode]
            assert "ABORT" not in h.holds
            if mode == "walk":
                assert h.twists[-1].linear.y > 0. and h.twists[-1].angular.z == .5
            send(joy())
            h.wait(lambda: "ABORT" in h.holds)
            h.delay.set_result(True)
            h.wait(lambda: not h.ctx.busy and h.ctx.cancelled is None)
            assert h.holds.count("ABORT") == 1
        assert h.twists[-1] == Twist()
    finally:
        h.executor.remove_node(bridge)
        bridge.destroy_node()


def test_direct_control_conflict(setup):
    h = setup
    other = h.node.create_publisher(Twist, "cmd_vel", 1)
    h.wait(lambda: h.runner.count_publishers("cmd_vel") > 1)
    h.remote.publish(RemoteCmd(mode="home"))
    h.spin(.25)
    assert not h.modes and not h.twists
    h.node.destroy_publisher(other)
