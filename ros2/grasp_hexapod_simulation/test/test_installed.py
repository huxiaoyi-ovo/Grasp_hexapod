"""Exercise installed launch files. Run with an isolated local ROS domain."""
from contextlib import contextmanager
import csv
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import pytest
import rclpy
from sensor_msgs.msg import JointState

from grasp_hexapod_simulation.model import NAMES, STAND, URDF, local_only
from grasp_hexapod_simulation.isaac_replay import HEADER


@pytest.fixture
def probe(monkeypatch, tmp_path):
    monkeypatch.setenv("TMPDIR", str(tmp_path))
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    local_only()
    rclpy.init(args=[])
    node = rclpy.create_node("probe", namespace="/hexapod_sim/test_" + uuid.uuid4().hex)
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


@contextmanager
def launched(node, filename, *options):
    args = ["ros2", "launch", "grasp_hexapod_simulation", filename,
            "namespace:=" + node.get_namespace(), *options]
    process = subprocess.Popen(args, start_new_session=True)
    try:
        yield process
    finally:
        if process.poll() is None:
            # Let launch fan out SIGINT once. Only reap the group if shutdown hangs.
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
                raise
        assert process.returncode == 0


def spin(node, process, until, timeout):
    deadline = time.monotonic() + timeout
    while not until() and time.monotonic() < deadline and process.poll() is None:
        rclpy.spin_once(node, timeout_sec=0.02)


def check_topics(node, name, commands=False):
    ns = node.get_namespace()
    pubs = {topic for topic, _ in node.get_publisher_names_and_types_by_node(name, ns)}
    subs = {topic for topic, _ in node.get_subscriber_names_and_types_by_node(name, ns)}
    assert pubs - {"/rosout", "/parameter_events"} == {ns + "/joint_states"}
    assert subs - {"/parameter_events", "/clock"} == ({ns + "/joint_commands"} if commands else set())
    pubs = {topic for topic, _ in node.get_publisher_names_and_types_by_node("robot_state_publisher", ns)}
    assert pubs - {"/rosout", "/parameter_events"} == {ns + "/" + key for key in
                                                      ("tf", "tf_static", "robot_description")}


def replay_graph_ready(node):
    ns = node.get_namespace()
    rsp = "robot_state_publisher"
    required = {("isaac_replay", ns), (rsp, ns)}
    if not required.issubset(node.get_node_names_and_namespaces()):
        return False

    def present(query, topic, name):
        return any(info.node_name == name and info.node_namespace == ns
                   for info in query(ns + "/" + topic))

    return (present(node.get_publishers_info_by_topic, "joint_states", "isaac_replay")
            and present(node.get_subscriptions_info_by_topic, "joint_states", rsp)
            and all(present(node.get_publishers_info_by_topic, topic, rsp)
                    for topic in ("tf", "tf_static", "robot_description")))


def test_installed_replay(probe, tmp_path):
    path = tmp_path / "trace.csv"
    rows = []
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        for i in range(31):
            actual = list(STAND.values())
            actual[3] += i * 0.001
            rows.append(actual)
            writer.writerow([i, i * (1 / 30), "initialize", 0, 0, 0, 0, *STAND.values(), *actual])
    msgs = []
    with launched(probe, "isaac_replay.launch.py", "trace:=" + str(path)) as process:
        # The probe is the second subscriber. Do not unlock this short recording
        # until both nodes and their endpoints are visible and checked.
        spin(probe, process, lambda: replay_graph_ready(probe), 7)
        assert replay_graph_ready(probe), "replay graph did not become ready"
        check_topics(probe, "isaac_replay")
        probe.create_subscription(JointState, "joint_states", msgs.append, 100)
        spin(probe, process, lambda: len(msgs) == len(rows), 5)
        assert process.wait(timeout=10) == 0
    assert all(tuple(msg.name) == NAMES for msg in msgs)
    assert [list(msg.position) for msg in msgs] == rows
    stamps = [msg.header.stamp for msg in msgs]
    assert all((a.sec, a.nanosec) < (b.sec, b.nanosec) for a, b in zip(stamps, stamps[1:]))
    duration = stamps[-1].sec - stamps[0].sec + (stamps[-1].nanosec - stamps[0].nanosec) * 1e-9
    assert duration == pytest.approx(1.0, abs=0.1)


@pytest.mark.skipif(os.environ.get("HEXAPOD_GAZEBO_SMOKE") != "1", reason="optional Harmonic smoke")
@pytest.mark.parametrize("commands", [False, True])
def test_installed_gazebo(probe, tmp_path, commands):
    frames = []
    probe.create_subscription(JointState, "joint_states", frames.append, 100)
    goal = list(STAND.values())
    index = NAMES.index("lf_thigh_joint")
    goal[index] += 0.025
    with launched(probe, "gazebo.launch.py", "enable_commands:=" + str(commands).lower()) as process:
        spin(probe, process, lambda: len(frames) >= 65, 30)
        assert len(frames) >= 65 and all(tuple(m.name) == NAMES and len(m.position) == 18
                                         for m in frames)
        check_topics(probe, "gazebo_runner", commands)
        start = frames[-1].position[index]
        print("initial", start, "max stand error", max(abs(q - v) for q, v in
                                                       zip(STAND.values(), frames[-1].position)))
        if commands:
            pub = probe.create_publisher(JointState, "joint_commands", 1)
            spin(probe, process, lambda: pub.get_subscription_count() > 0, 3)
            assert pub.get_subscription_count() > 0
            target = JointState(name=list(NAMES), position=goal)
            pub.publish(target)
            spin(probe, process, lambda: False, 0.4)
            assert abs(frames[-1].position[index] - start) < 0.001
            for _ in range(30):
                target.header.stamp = probe.get_clock().now().to_msg()
                pub.publish(target)
                spin(probe, process, lambda: False, 0.07)
            first = frames[-1].position[index]
            count = len(frames)
            spin(probe, process, lambda: False, 6.0)
            assert len(frames) >= count + 60
            last = [msg.position[index] for msg in frames[-60:]]
            print("target", goal[index], "first readback", first, "last", last[-1],
                  "last 60 mean", sum(last) / len(last), "frames", len(frames))
            # Only check response direction. Record the tracking error without tuning the plant.
            assert min(last) > start
    assert not list(tmp_path.glob("hexapod_gz_*"))


@pytest.mark.skipif(os.environ.get("HEXAPOD_GAZEBO_SMOKE") != "1", reason="optional Harmonic smoke")
def test_harmonic_world(tmp_path, monkeypatch):
    from grasp_hexapod_simulation.world import make_world

    monkeypatch.setenv("GZ_HOMEDIR", str(tmp_path))
    before = URDF.read_bytes()
    world = ET.parse(make_world(tmp_path)).find("world")
    assert URDF.read_bytes() == before
    assert float(world.findtext("physics/max_step_size")) == 0.0005
    assert world.find("model[@name='ground']/link/collision/geometry/plane") is not None
    robot = world.find("model[@name='grasp_hexapod']")
    assert float(robot.findtext("pose").split()[2]) > 0
    for uri in robot.findall(".//uri"):
        assert uri.text.startswith("file://") and Path(uri.text[7:]).is_file()
    plugins = robot.findall("plugin[@name='gz::sim::systems::JointPositionController']")
    assert [p.findtext("joint_name") for p in plugins] == list(NAMES)
    for name, plugin in zip(NAMES, plugins):
        limits = robot.find(f"joint[@name='{name}']/axis/limit")
        expected = ET.fromstring(before).find(f"joint[@name='{name}']/limit")
        for key in ("lower", "upper"):
            assert float(limits.findtext(key)) + STAND[name] == pytest.approx(float(expected.get(key)))
        for key in ("effort", "velocity"):
            assert float(limits.findtext(key)) == float(expected.get(key))
        effort = float(expected.get("effort"))
        for key, value in dict(p_gain=100, d_gain=0.8, i_gain=0, initial_position=0,
                               cmd_min=-effort, cmd_max=effort).items():
            assert float(plugin.findtext(key)) == value
