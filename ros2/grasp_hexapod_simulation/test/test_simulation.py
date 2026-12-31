import csv

import pytest
import rclpy
from sensor_msgs.msg import JointState

from grasp_hexapod_simulation import gazebo_runner, isaac_replay
from grasp_hexapod_simulation.model import (
    LIMITS, NAMES, STAND, in_limits, namespace, offsets, original,
)

POSE = list(STAND.values())
JOINTS = tuple(f"{leg}_{joint}_joint" for leg in ("lb", "lf", "lm", "rb", "rf", "rm")
               for joint in ("thigh", "knee", "ankle"))


def message():
    msg = JointState(name=list(NAMES), position=POSE)
    msg.header.stamp.sec = 2
    return msg


def test_installed_standing_pose_and_order():
    assert NAMES == JOINTS and in_limits(POSE)
    msg = message()
    msg.position[3] += 0.025
    msg.name = list(reversed(msg.name))
    msg.position = list(reversed(msg.position))
    stamp, delta = offsets(msg, 2_200_000_000, 0)
    assert stamp == 2_000_000_000
    assert delta == pytest.approx([0.0] * 3 + [0.025] + [0.0] * 14)
    msg.position = list(reversed(delta))
    msg.velocity = [float(i) for i in reversed(range(18))]
    msg.effort = list(reversed(POSE))
    actual, velocity, effort = original(msg)
    assert actual[3] == pytest.approx(POSE[3] + 0.025)
    assert velocity == list(range(18)) and effort == POSE


@pytest.mark.parametrize("sec,nano,now,prev", [
    (0, 0, 0, 0), (1, 0, 1_200_000_001, 0), (1, 1, 1_000_000_000, 0),
    (2, 0, 2_000_000_000, 2_000_000_000), (1, 10**9, 2_000_000_000, 0),
])
def test_command_time_guard(sec, nano, now, prev):
    msg = message()
    msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nano
    with pytest.raises(ValueError):
        offsets(msg, now, prev)


@pytest.mark.parametrize("field,values", [
    ("name", list(NAMES[:-1])), ("name", [NAMES[0]] * 18),
    ("name", [*NAMES[:-1], "alien"]), ("position", []),
    ("position", POSE[:-1]), ("position", [float("nan")] * 18),
    ("position", [LIMITS[NAMES[0]][1] + 0.001, *POSE[1:]]),
    ("velocity", [0.0] * 18), ("effort", [0.0] * 18), ("effort", [1.0]),
])
def test_reject_malformed_commands(field, values):
    msg = message()
    setattr(msg, field, values)
    with pytest.raises(ValueError):
        offsets(msg, 2_000_000_000, 0)


@pytest.mark.parametrize("name", ["", "/", "hexapod_sim", "/foo", "/hexapod_simulator/gz",
                                  "hexapod_sim/../other", "hexapod_sim/gz/", "hexapod_sim/1"])
def test_reject_non_private_namespace(name):
    with pytest.raises(ValueError):
        namespace(name)


@pytest.mark.parametrize("mapping", [
    "joint_states:=/joint_states", "joint_states:=/hexapod_sim/other/joint_states",
    "joint_commands:=/board", "__ns:=/real",
])
def test_reject_remaps_before_loading_world_or_trace(tmp_path, mapping):
    rclpy.init(args=[])
    node = rclpy.create_node("test_remap", namespace="/hexapod_sim/test",
                             cli_args=["--ros-args", "-r", mapping])
    try:
        with pytest.raises(ValueError, match="namespace|remap"):
            gazebo_runner.run(node, tmp_path)
        if not mapping.startswith("joint_commands"):
            with pytest.raises(ValueError, match="namespace|remap"):
                isaac_replay.replay(node)
        assert not list(tmp_path.iterdir())
    finally:
        node.destroy_node()
        rclpy.shutdown()


def trace():
    header = ["frame", "time_s", "stage", "vx", "vy", "vz", "wz"]
    header.extend("target_" + name for name in JOINTS)
    header.extend("actual_" + name for name in JOINTS)
    return [header] + [[i, i / 30, "initialize", 0, 0, 0, 0, *POSE, *[0.0] * 18]
                       for i in range(3)]


def load(tmp_path, rows):
    path = tmp_path / "servo_trace.csv"
    with path.open("w", newline="") as stream:
        csv.writer(stream).writerows(rows)
    return isaac_replay.load_trace(path)


def test_trace_uses_actual_only(tmp_path):
    assert load(tmp_path, trace()) == [(i / 30, [0.0] * 18) for i in range(3)]


@pytest.mark.parametrize("row,col,value", [
    (0, 8, "unknown"), (1, 0, 1), (3, 0, 1), (1, 1, 0.1), (3, 1, 0),
    (2, 1, "inf"), (3, 1, 2.5), (3, 2, "other"), (2, 3, "nan"),
    (1, 7, -99), (1, 24, "inf"), (2, 25, ""), (3, 42, 99),
])
def test_invalid_trace(tmp_path, row, col, value):
    rows = trace()
    rows[row][col] = value
    with pytest.raises(ValueError):
        load(tmp_path, rows)


@pytest.mark.parametrize("rows", [[], trace()[:1], trace() + [[]], trace() + [[1, 2, 3]]])
def test_empty_or_incomplete_trace(tmp_path, rows):
    with pytest.raises(ValueError):
        load(tmp_path, rows)
