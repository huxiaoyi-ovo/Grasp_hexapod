"""Short, offline tests. Long recovery and release are explicit opt-ins."""

import json
from pathlib import Path
import time
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from grasp_hexapod_msgs.msg import ModeStatus
from grasp_hexapod_msgs.srv import SimInject
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from grasp_hexapod_bringup import launches
from grasp_hexapod_bringup.common import MODE, SHARE, local_environment, namespace
from grasp_hexapod_bringup.launches import options, setup as build_launch
from grasp_hexapod_bringup.sequence import Feedback, LEGS, Sequencer, sequence
from grasp_hexapod_bringup.sim_inputs import ACTIONS, INJECT, LOCK, STATE, SimInputs, fixes


def test_installed_environment():
    control = Path(get_package_share_directory("grasp_hexapod_control"))
    assert (control / "fixtures/full.png").is_file()
    env = local_environment()
    assert env["RMW_IMPLEMENTATION"] == "rmw_fastrtps_cpp"
    assert env["FASTRTPS_DEFAULT_PROFILES_FILE"] == str(SHARE / "config/sim_only_fastdds.xml")
    assert "FASTRTPS_DEFAULT_PROFILES_FILE" not in local_environment(False)
    assert namespace("hexapod_sim/team") == "/hexapod_sim/team"


@pytest.mark.parametrize("invalid", ["", "/", "robot", "/hexapod_simulator", "hexapod_sim/../x"])
def test_namespace(invalid):
    with pytest.raises(ValueError):
        namespace(invalid)


def plan(entry, **overrides):
    context = LaunchContext()
    values = dict(options(entry), namespace="hexapod_sim/a", stop_after="")
    for action in launches.description(entry).entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    values.update(overrides)
    context.launch_configurations.update({
        k: str(v).lower() if isinstance(v, bool) else v for k, v in values.items()})
    return build_launch(context, entry)


def test_launch_ownership_and_fixtures():
    assert not options("demo")["enable_tasks"]
    assert not options("full_mission")["start_sequence"]
    assert len(plan("demo")) == 9
    assert len(plan("demo", remote_test=True)) == 10
    assert len(plan("full_mission", start_sequence=True, use_sim_fixture=True)) == 9
    assert len(plan("phase1_visual_bench", start_sequence=True)) == 4
    assert len(plan("phase1_visual", start_perception=True)) == 6
    assert len(plan("full_mission", start_perception=True, detector_backend="tensorrt",
                    engine_cache_dir="/private/Cache")) == 6
    assert len(plan("full_mission", start_sequence=True, stop_after="approach")) == 4
    with pytest.raises(ValueError, match="use_sim_fixture"):
        plan("full_mission", start_sequence=True)
    for key in ("remote_test", "enable_tasks"):
        with pytest.raises(ValueError, match="start_sequence"):
            plan("demo", start_sequence=True, **{key: True})


def test_sequence_options():
    phase = ["home", "spin_search", "approach"]
    assert sequence(True, False, "") == phase
    assert sequence(False, False, "") == phase + ["climb", "dock"]
    assert sequence(False, True, "") == phase + ["climb", "home", "dock"]
    assert sequence(False, True, "home") == ["home"]
    assert sequence(False, True, "climb") == phase + ["climb"]
    with pytest.raises(ValueError):
        sequence(True, False, "dock")


def test_no_followup_after_failed_mode():
    calls = []

    def call(req):
        mode = req.target_mode
        calls.append(mode)
        return SimpleNamespace(done=lambda: True, result=lambda: SimpleNamespace(
            success=mode != "spin_search", message="fixture result"))

    runner = SimpleNamespace(enabled=True, modes=sequence(False, False, ""),
                             preflight=lambda: None, wait=lambda *args: None,
                             exclusive=lambda: None, client=SimpleNamespace(call_async=call),
                             get_logger=lambda: SimpleNamespace(info=lambda text: None))
    with pytest.raises(RuntimeError, match="spin_search failed"):
        Sequencer.run(runner)
    assert calls == ["home", "spin_search"]


def test_joint_feedback_continuity():
    gate = Feedback()
    for i in range(12):
        now = 1000000000 + i * 33000000
        for leg in LEGS:
            msg = JointState(name=[f"{leg}_{k}_joint" for k in ("thigh", "ankle", "knee")],
                             position=[0., 0., 0.])
            msg.header.stamp.sec = 1
            msg.header.stamp.nanosec = i * 33000000
            gate.accept(leg, msg, now, now * 1e-9)
        assert gate.ready(now, now * 1e-9) == (i == 11)
    assert not gate.ready(now, now * 1e-9 + .3)
    gate.accept(leg, msg, now, now * 1e-9)
    assert not gate.ready(now, now * 1e-9)
    msg.position[2] = float("nan")
    msg.header.stamp.nanosec += 1
    gate.accept(leg, msg, now + 1, now * 1e-9)
    assert not gate.history[leg]


@pytest.fixture
def ros():
    rclpy.init(args=[])
    yield
    rclpy.shutdown()


@pytest.mark.parametrize("rule", ["fix:=/robot/fix", "fix:=grasp_hexapod/xiaolan/rtk/fix",
                                  "dock_camera/image_raw:=camera/color/image_raw",
                                  "grasp_hexapod/sim_inject:=/out",
                                  "grasp_hexapod/dock/lock_confirmed:=/out"])
def test_sim_remap_rejected(ros, rule):
    with pytest.raises(ValueError, match="remapping"):
        SimInputs(cli_args=["--ros-args", "-r", rule])


def test_sequence_remap_rejected(ros):
    with pytest.raises(ValueError, match="remapping"):
        Sequencer(cli_args=["--ros-args", "-r", "grasp_hexapod/switch_mode:=/elsewhere"])


def test_injection_and_fresh_lock(ros):
    node = SimInputs(namespace="/hexapod_sim/fixture_test")
    probe = Node("probe", namespace=node.get_namespace())
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)
    statuses, locks = [], []
    probe.create_subscription(Bool, LOCK, locks.append, 2)
    probe.create_subscription(String, STATE, lambda msg: statuses.append(json.loads(msg.data)), 2)
    pub = probe.create_publisher(ModeStatus, MODE, 5)
    client = probe.create_client(SimInject, INJECT)

    def wait(predicate):
        end = time.monotonic() + 4.
        while not predicate():
            assert time.monotonic() < end
            executor.spin_once(timeout_sec=.02)

    def inject(action):
        result = client.call_async(SimInject.Request(action=action))
        wait(result.done)
        return result.result().success

    try:
        wait(lambda: statuses and pub.get_subscription_count() and node.lock.get_subscription_count()
             and client.service_is_ready())
        assert not statuses[0]["landed"] and not statuses[0]["can_lock"]
        assert not inject("lock") and not inject("bogus")
        for action, (name, value) in ACTIONS.items():
            assert inject(action)
            wait(lambda: statuses[-1][name] == value)
        msg = ModeStatus(run=1, mode="dock", status="running", message="dock:aligned")
        msg.header.stamp = probe.get_clock().now().to_msg()
        msg.header.stamp.sec -= 3
        pub.publish(msg)
        wait(lambda: node.mode.run == 1)
        assert not inject("lock")
        msg.header.stamp = probe.get_clock().now().to_msg()
        pub.publish(msg)
        wait(node.can_lock)
        assert not locks
        assert inject("lock") and not inject("lock")
        wait(lambda: len(locks) == 1)
        assert locks[0].data
        point = PoseStamped().pose.position
        board, base = fixes(msg.header.stamp, point, False)
        assert board.position_covariance[8] == .0001 and base.position_covariance[8] == .09
    finally:
        executor.shutdown()
        node.destroy_node()
        probe.destroy_node()


@pytest.mark.parametrize("case", ["normal", "early", "nonzero", "timeout", "descendant"])
def test_acceptance_cleanup_children(monkeypatch, case):
    from grasp_hexapod_bringup import mission_acceptance as mission
    from signal import SIGINT, SIGTERM, SIGKILL
    import subprocess

    class Child:
        def __init__(self, pid, name, behavior):
            self.pid, self.args, self.behavior = pid, [name], behavior
            self.returncode = 0 if behavior == "early" else None
            self.signals = []

        def send_signal(self, sig):
            self.signals.append(sig)
            if self.behavior not in ("timeout", "descendant"):
                self.returncode = 3 if self.behavior == "nonzero" else 0

        def poll(self):
            return self.returncode

        def wait(self, timeout):
            if self.returncode is None:
                raise subprocess.TimeoutExpired(self.args, timeout)
            return self.returncode

    clean = Child(101, "imu_node", "normal")
    other = Child(102, "sensor_health_monitor", case)
    escalated, closed, logged = [], [], []

    def killpg(pid, sig):
        assert pid == other.pid and case in ("timeout", "descendant")
        escalated.append(sig)
        if sig == SIGKILL or (sig == SIGTERM and case == "descendant"):
            other.returncode = -sig

    monkeypatch.setattr(mission, "os", SimpleNamespace(
        killpg=killpg, getpgrp=lambda: 100, close=closed.append))
    exercise = SimpleNamespace(processes=[clean, other], ports={"test": (8, 9)},
                               log=lambda *parts: logged.append(parts))
    if case == "normal":
        mission.Acceptance.close(exercise)
    else:
        with pytest.raises(RuntimeError, match="sensor_health_monitor") as error:
            mission.Acceptance.close(exercise)
        assert ("timeout" in str(error.value)) == (case in ("timeout", "descendant"))
    assert clean.signals == [SIGINT] and other.signals == ([] if case == "early" else [SIGINT])
    assert closed == [8, 9] and not exercise.ports and len(logged) == 2
    assert escalated == {"timeout": [SIGTERM, SIGKILL],
                         "descendant": [SIGTERM, 0, SIGKILL]}.get(case, [])


@pytest.mark.parametrize("failed", [False, True])
def test_acceptance_cleanup_preserves_failure(monkeypatch, failed, capsys):
    from grasp_hexapod_bringup import mission_acceptance as mission

    events = []

    def startup(_direct):
        if failed:
            raise ValueError("original mission failure")

    def close():
        events.append("close")
        raise RuntimeError("sensor_health_monitor exit 1")

    exercise = SimpleNamespace(startup=startup, close=close, destroy_node=lambda: events.append("destroy"))
    monkeypatch.setattr(mission, "Acceptance", lambda direct: exercise)
    monkeypatch.setattr(mission, "local_environment", lambda _: {})
    monkeypatch.setattr(mission.sys, "argv", ["mission_acceptance", "--smoke"])
    monkeypatch.setattr(mission, "rclpy", SimpleNamespace(
        init=lambda args: None, try_shutdown=lambda: events.append("shutdown")))
    if failed:
        with pytest.raises(ValueError, match="original mission failure"):
            mission.main()
        assert "sensor_health_monitor exit 1" in capsys.readouterr().err
    else:
        with pytest.raises(RuntimeError, match="sensor_health_monitor exit 1"):
            mission.main()
    assert events == ["close", "destroy", "shutdown"]


@pytest.mark.parametrize("entry", ["full_chain", "full_mission", "phase1_visual"])
def test_detector_backends(monkeypatch, entry):
    monkeypatch.setattr(launches, "Node", SimpleNamespace)

    def detectors(**kwargs):
        return [action for action in plan(entry, **kwargs)
                if action.executable == "xiaolan_yolo_node"]

    assert not detectors()
    for expected, cache in (("cpu", ""), ("cuda", ""), ("tensorrt", "/private/Engine Cache"),
                            ("tensorrt_native", "/private/Native")):
        settings = {} if expected == "cpu" else dict(detector_backend=expected, engine_cache_dir=cache)
        detector, = detectors(start_perception=True, **settings)
        assert detector.namespace == "/hexapod_sim/a"
        params, = detector.parameters
        assert params["backend"] == expected
        assert params["engine_cache_dir"].evaluate(LaunchContext()) == cache
    if entry == "full_mission":
        assert not detectors(start_perception=True, use_sim_fixture=True)
        with pytest.raises(ValueError, match="simulated fixture"):
            detectors(start_perception=True, use_sim_fixture=True, detector_backend="cuda")


@pytest.mark.parametrize("settings,reason", [
    (dict(detector_backend="cuda"), "start_perception"),
    (dict(detector_backend="tensorrt_native", engine_cache_dir="/private"), "start_perception"),
    (dict(start_perception=True, detector_backend="tensorrt_native"), "absolute engine_cache_dir"),
    (dict(start_perception=True, detector_backend="tensorrt_native", engine_cache_dir="relative"),
     "absolute engine_cache_dir"),
    (dict(engine_cache_dir="/cache"), "start_perception"),
    (dict(start_perception=True, detector_backend="unknown"), "detector_backend"),
    (dict(start_perception=True, detector_backend="tensorrt"), "absolute engine_cache_dir"),
    (dict(start_perception=True, detector_backend="tensorrt", engine_cache_dir="relative"),
     "absolute engine_cache_dir"),
])
def test_detector_invalid_options(settings, reason):
    with pytest.raises(ValueError, match=reason):
        plan("full_chain", **settings)


@pytest.mark.parametrize("entry", ["demo", "phase1_visual_bench"])
def test_detector_options_not_exposed(entry):
    declared = {a.name for a in launches.description(entry).entities
                if isinstance(a, DeclareLaunchArgument)}
    assert not declared.intersection({"detector_backend", "engine_cache_dir"})
