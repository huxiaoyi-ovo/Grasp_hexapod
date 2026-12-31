import json
import math
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from grasp_hexapod_msgs.msg import ModeStatus
import pytest
from rclpy.serialization import serialize_message
import rosbag2_py as bags
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from grasp_hexapod_diagnostics import analyze as diag

NS = "/hexapod_sim/test"
T = 1_800_000_000_000_000_000
STEP = 33_333_333


def stamped(msg, stamp):
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    return msg


def pose(leg, t, q):
    names = [leg + "_" + key + "_joint" for key in ("ankle", "thigh", "knee")]
    return stamped(JointState(name=names, position=[q[2], q[0], q[1]]), t)


def target(q, enabled=1.0):
    return Float64MultiArray(data=[enabled, *q, *([0.0] * 6)])


def frames(n=90):
    for i in range(n):
        t = T + i * STEP
        q = [0.1 * math.sin(0.15*i), 0.2, -0.3]
        actual = [0.1 * math.sin(0.15*(i-2)), 0.21, -0.3]
        for leg in ("lb", "lf", "lm", "rb", "rf", "rm"):
            yield leg + "_des", target(q), t
            if leg != "lf" or i != 12:
                yield leg + "_pos", pose(leg, t, actual), t + 2_000_000


def metadata(name, cls, index):
    info = dict(name=name, type=cls.__module__.split(".")[0] + "/msg/" + cls.__name__,
                serialization_format="cdr")
    try:
        return bags.TopicMetadata(id=index, **info)
    except TypeError:  # Humble does not require a topic ID.
        return bags.TopicMetadata(**info)


def write_bag(path, kind="sqlite3", bad_type=False):
    writer = bags.SequentialWriter()
    writer.open(bags.StorageOptions(uri=str(path), storage_id=kind), bags.ConverterOptions("", ""))
    types = {NS + "/" + key: cls for key, cls in diag.TOPICS.items()}
    other = NS + "_other/lb_pos"
    types[other] = Twist
    if bad_type:
        types[NS + "/lb_pos"] = Twist
    for i, (name, cls) in enumerate(types.items(), 1):
        writer.create_topic(metadata(name, cls, i))
    cmd = Twist()
    cmd.linear.x = 0.04
    events = list(frames())
    for i, status in enumerate(("running", "running", "success")):
        t = T + STEP * i
        events.append((diag.MODE, stamped(ModeStatus(run=2, mode="walk", status=status), t), t))
        events.append(("cmd_vel", cmd, t))
    events.extend([
        ("lb_pos", pose("lb", T, [0.] * 3), T + 3_000_000),
        ("lf_pos", pose("lf", T - 1, [0.] * 3), T + 4_000_000),
        ("rb_pos", pose("lb", T + 1, [0.] * 3), T + 5_000_000),
        ("rm_pos", pose("rm", T + 10**9, [0.] * 3), T + 6_000_000),
        ("lf_des", target([float("nan"), 0., 0.]), T + 7_000_000),
        ("lm_des", Float64MultiArray(data=[1.]), T + 8_000_000),
        ("rb_des", target([0.] * 3, 2.), T + 9_000_000),
    ])
    writer.write(other, serialize_message(cmd), T)
    for key, msg, t in sorted(events, key=lambda row: row[2]):
        if bad_type and key == "lb_pos":
            msg = cmd
        writer.write(NS + "/" + key, serialize_message(msg), t)
    if hasattr(writer, "close"):
        writer.close()
    del writer


def run(path, ns=NS):
    exe = Path(get_package_prefix("grasp_hexapod_diagnostics")) / "lib/grasp_hexapod_diagnostics/motion_diag_analyze"
    return subprocess.run([str(exe), str(path), "--namespace", ns], cwd=path.parent,
                          text=True, capture_output=True, timeout=15)


@pytest.mark.parametrize("kind", ["sqlite3", "mcap"])
def test_installed_cli(tmp_path, kind):
    if kind == "mcap" and (not hasattr(bags, "get_registered_writers") or
                           kind not in bags.get_registered_writers() or kind not in bags.get_registered_readers()):
        pytest.skip("MCAP plugin not available")
    path = tmp_path / "synthetic"
    write_bag(path, kind)
    files = set(tmp_path.rglob("*"))
    before = {f: f.stat().st_mtime_ns for f in files if f.is_file()}
    proc = run(path, NS.lstrip("/"))
    assert proc.returncode == 0, proc.stderr
    assert set(tmp_path.rglob("*")) == files
    assert {f: f.stat().st_mtime_ns for f in before} == before
    result = json.loads(proc.stdout, parse_constant=pytest.fail)
    assert result["namespace"] == NS and result["overlap_start_ns"] == T
    assert result["overlap_end_ns"] == T + STEP * 89
    assert len(result["legs"]) == 6
    assert result["legs"]["lf"]["feedback"]["gaps"] == 1
    assert result["legs"]["lf"]["feedback_count"] == 89
    lb = result["legs"]["lb"]
    assert lb["feedback_count"] == lb["target_count"] == 90
    assert lb["receipt_delay_p95_ms"] == pytest.approx(2)
    joints = lb["tracking"]["joints"]
    assert joints["thigh"]["lag_ms"] == pytest.approx(65, abs=5)
    assert joints["knee"]["lag_ms"] is None
    assert joints["knee"]["err_mean_deg"] == pytest.approx(math.degrees(0.01))
    assert joints["ankle"]["err_rms_deg"] == 0
    assert "clip" not in proc.stdout and '"_' not in proc.stdout
    assert result["cmd_vel"]["max_linear_xy_m_s"] == 0.04
    assert [s["status"] for s in result["mode_segments"]] == ["running", "success"]
    assert result["dropped"] == {
        "lb_pos": {"duplicate_or_reordered": 1}, "lf_pos": {"duplicate_or_reordered": 1},
        "rb_pos": {"joint_names": 1}, "rm_pos": {"invalid_header_time": 1},
        "lf_des": {"invalid_target": 1}, "lm_des": {"invalid_target": 1},
        "rb_des": {"invalid_target": 1}}


def test_cli_missing_or_wrong_topic(tmp_path):
    path = tmp_path / "bad"
    write_bag(path, bad_type=True)
    wrong = run(path)
    assert wrong.returncode != 0 and not wrong.stdout and "JointState" in wrong.stderr
    missing = run(path, "other")
    assert missing.returncode != 0 and not missing.stdout and "missing" in missing.stderr


@pytest.mark.parametrize("ns", ["", "/", "robot//a", "robot/../a", "/robot/", "robot/02"])
def test_namespace(ns):
    with pytest.raises(ValueError):
        diag.namespace(ns)


def test_nonoverlap_and_span():
    source = list(frames(20))
    with pytest.raises(ValueError, match="no overlap"):
        diag.analyze(((k, m, t + 10**9 if k == "lb_des" else t) for k, m, t in source), NS)
    with pytest.raises(ValueError, match="span"):
        diag.analyze(source + [("lb_des", target([0.] * 3), T + 10**15)], NS)
    with pytest.raises(ValueError, match="insufficient"):
        diag.analyze(((k, m, t) for k, m, t in source if k != "lf_des"), NS)


def test_no_tracking_across_disabled_commands():
    source = []
    for key, msg, t in frames(9):
        if key == "lb_des" and t == T + 4 * STEP:
            msg.data[0] = 0.0
        source.append((key, msg, t))
    result = diag.analyze(source, NS)
    assert result["legs"]["lb"]["tracking"] is None
    assert result["legs"]["lb"]["off_count"] == 1
    assert result["legs"]["lf"]["tracking"] is not None
    assert result["cmd_vel"] is None and result["mode_segments"] is None


@pytest.mark.parametrize("fault", ["name", "size", "finite", "nanosec", "stamp", "receive"])
def test_malformed_feedback(fault):
    msg = pose("lf", T, [0.] * 3)
    if fault == "name":
        msg.name[0] = msg.name[1]
    elif fault == "size":
        msg.position.pop()
    elif fault == "finite":
        msg.position[2] = float("nan")
    elif fault == "nanosec":
        msg.header.stamp.nanosec = 10**9
    elif fault == "stamp":
        stamped(msg, 0)
    with pytest.raises(ValueError):
        diag.unpack("lf_pos", msg, 0 if fault == "receive" else T)
