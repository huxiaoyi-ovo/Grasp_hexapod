"""Local HTTP and ROS checks. No hardware processes or simulated motion services."""
from http.client import HTTPConnection
import json
import threading
import time
from unittest.mock import Mock

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.task import Future
from grasp_hexapod_msgs.msg import ModeStatus, BtStateArray
from sensor_msgs.msg import Image, Joy
from std_msgs.msg import String

from grasp_hexapod_dashboard.http import Server, command
from grasp_hexapod_dashboard.media import jpeg
from grasp_hexapod_dashboard.node import BT, CMD, HOLD, MODE, SIM, Dashboard, sim_state

NS = "/hexapod_sim/dash_test"
REQUEST = b'{"kind":"mode","value":"home"}'
SIM_DATA = dict(landed=False, encoder=True, rtk_ok=True, front=True, dock=True, can_lock=False,
                mode="", run=0, status="idle", message="")


@pytest.fixture
def ros():
    rclpy.init(args=[])
    yield
    rclpy.shutdown()


@pytest.fixture
def http(ros):
    backend = Dashboard(namespace=NS)
    server = Server(backend, 0)
    worker = threading.Thread(target=lambda: server.serve_forever(.01), daemon=True)
    worker.start()

    def fetch(body=REQUEST, method="POST", path="/api/command", **extra):
        link = HTTPConnection("127.0.0.1", server.server_port, timeout=1.)
        headers = {"Origin": "http://"+server.authority, "Content-Type": "application/json"}
        link.request(method, path, body, {**headers, **extra})
        reply = link.getresponse()
        data = reply.read()
        link.close()
        return reply.status, data
    yield fetch
    server.shutdown()
    server.server_close()
    worker.join()
    backend.destroy_node()


def test_loopback_read_only(http):
    assert http()[0] == 403
    assert http(method="GET", path="/")[0] == 200
    assert http(method="GET", path="/app.js")[0] == 200
    assert http(method="GET", path="/api/state")[0] == 200
    assert http(method="GET", path="/../package.xml")[0] == 404
    assert http(path="/api/unknown")[0] == 404


def test_reject_origin_host_type_and_size(http):
    assert http(Host="example.invalid")[0] == 403
    assert http(Origin="http://127.0.0.1:1")[0] == 403
    assert http(**{"Content-Type": "text/plain"})[0] == 415
    assert http(b"x"*1025)[0] == 413
    assert http(b"null")[0] == 400
    assert http(b"{}")[0] == 400


@pytest.mark.parametrize("data", [
    b'{"kind":"mode","value":"unknown"}', b'{"kind":"sim","value":"auto_lock"}',
    b'{"kind":"joy","value":{"axes":[0,NaN,0,0],"buttons":[0,0,0,0,0]}}',
    b'{"kind":"joy","value":{"axes":[0,1e999,0,0],"buttons":[0,0,0,0,0]}}',
    b'{"kind":"joy","value":{"axes":[0,true,0,0],"buttons":[0,0,0,0,0]}}',
    b'{"kind":"joy","value":{"axes":[0,0,0,0],"buttons":[1,1,0,0,0]}}',
    b'{"kind":"lora","value":"HOME","value":"DEPLOY"}', b'{"kind":"lora","value":"HOME","arg":0}'
])
def test_enum_shape_finite(data):
    with pytest.raises(ValueError):
        command(data)


@pytest.mark.parametrize("rule", ["joy:=/out", "grasp_hexapod/sim_inject:=/out", "fix:=joy",
                                  "grasp_hexapod/switch_mode:=/out", "camera/color/image_raw:=/out"])
def test_guard_remaps(ros, rule):
    with pytest.raises(ValueError):
        Dashboard(namespace=NS, cli_args=["--ros-args", "-r", rule])


def test_reject_root(ros):
    with pytest.raises(ValueError):
        Dashboard(namespace="/robot")


def test_jpeg_and_state_validation():
    for channels, enc in ((1, "mono8"), (3, "rgb8")):
        msg = Image(width=16, height=16, step=16*channels, encoding=enc, data=bytes(256*channels))
        assert jpeg(msg)[:2] == b"\xff\xd8"
        msg.step -= 1
        assert jpeg(msg) is None
    assert sim_state("[]") is None
    assert sim_state(json.dumps(dict(SIM_DATA, can_lock=1))) is None
    assert sim_state(json.dumps(SIM_DATA)) == SIM_DATA


@pytest.fixture
def pair(ros):
    dash = Dashboard(namespace=NS, parameter_overrides=[Parameter("enable_controls", value=True)])
    probe = Node("observer", namespace=NS)
    executor = SingleThreadedExecutor()
    for node in (dash, probe):
        executor.add_node(node)
    sim = probe.create_publisher(String, SIM, 2)
    mode = probe.create_publisher(ModeStatus, MODE, 2)
    bt = probe.create_publisher(BtStateArray, BT, 2)
    holds, commands, joys = [], [], []
    probe.create_subscription(String, HOLD, holds.append, 5)
    probe.create_subscription(String, CMD, commands.append, 5)
    probe.create_subscription(Joy, "joy", joys.append, 10)

    def wait(check):
        end = time.monotonic() + 3.
        while not check():
            assert time.monotonic() < end
            executor.spin_once(timeout_sec=.01)

    wait(lambda: all(p.get_subscription_count() for p in (sim, mode, bt, dash.hold, dash.joy))
         and dash.command.get_subscription_count() > 1)
    sim.publish(String(data=json.dumps(SIM_DATA)))
    m = ModeStatus(status="idle")
    t = BtStateArray(tree_name="主链", root_status="INVALID")
    m.header.stamp = t.header.stamp = probe.get_clock().now().to_msg()
    mode.publish(m)
    bt.publish(t)
    wait(lambda: {"mode", "sim", "bt"} <= dash.samples.keys())
    dash.profile = (True, False)
    dash.params_at = time.monotonic()
    yield dash, probe, holds, commands, joys, wait
    executor.shutdown()
    dash.destroy_node()
    probe.destroy_node()


def test_stale_refuses_actions_but_keeps_own_stop(pair):
    dash, probe, holds, commands, joys, wait = pair
    assert dash.dispatch("lora", "RECOVER")[0] == 202
    wait(lambda: commands)
    dash.cache("bt", dict(tree="主链", root="RUNNING"))
    dash.samples["sim"] = (time.monotonic()-2., SIM_DATA)
    assert not dash.channels()["lora"]
    assert dash.dispatch("lora", "RELEASE")[0] == 409
    assert dash.dispatch("stop", "ABORT")[0] == 202
    wait(lambda: len(commands) == 2)
    assert commands[1].data == "CMD,HEX,ABORT,NOW"


def test_manual_owner_and_generation(pair):
    dash, probe, holds, commands, joys, wait = pair
    dash.cache("mode", dict(status="running", mode="home", run=1))
    assert not dash.channels()["stop"]  # someone else's manual call
    dash.cache("mode", dict(status="idle", mode="", run=0))
    dash.remember("mode")
    dash.active["mode"] = ("home", Future(), time.monotonic())
    dash.cache("mode", dict(status="running", mode="home", run=1))
    dash.samples.pop("sim")
    assert dash.dispatch("stop", "ABORT")[0] == 202
    wait(lambda: holds)
    assert holds[0].data == "ABORT" and not commands
    dash.cache("mode", dict(status="running", mode="home", run=2))
    assert not dash.channels()["stop"]
    dash.active.clear()


def test_pending_manual_blocks_task_and_joy_timeout(pair):
    dash, probe, holds, commands, joys, wait = pair
    dash.active["grip"] = ("open", Future(), time.monotonic())
    assert dash.dispatch("lora", "RECOVER")[0] == 409
    dash.active.clear()
    dash.publish_joy({"axes": [0., .2, 0., 0.], "buttons": [0]*5})
    wait(lambda: len(joys) >= 2)
    assert joys[0].axes[1] > 0. and not any(joys[-1].axes)
    assert not any(joys[-1].buttons)


def test_lock_requires_matching_fresh_aligned_run(pair):
    dash, probe, holds, commands, joys, wait = pair
    dash.clients_by_kind["sim"] = Mock()
    dash.clients_by_kind["sim"].service_is_ready.return_value = True
    dash.cache("sim", dict(SIM_DATA, can_lock=True, run=1))
    assert not dash.channels()["lock"]
    dash.cache("mode", dict(mode="dock", status="running", message="dock:aligned", run=1))
    assert dash.channels()["lock"]
    dash.samples["mode"] = (0., dash.samples["mode"][1])
    assert not dash.channels()["lock"]
