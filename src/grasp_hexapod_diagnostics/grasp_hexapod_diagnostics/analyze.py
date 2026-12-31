"""Read a single instance of the installed ROS 2 wire format without joining a ROS graph."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import re
import sys

from geometry_msgs.msg import Twist
from grasp_hexapod_msgs.msg import ModeStatus
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py as bags
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import yaml

from . import _metrics as metrics

REQUIRED = {leg + "_pos": JointState for leg in metrics.LEGS}
REQUIRED.update({leg + "_des": Float64MultiArray for leg in metrics.LEGS})
MODE = "grasp_hexapod/mode_status"
TOPICS = {**REQUIRED, "cmd_vel": Twist, MODE: ModeStatus}
NS_PER_SEC = 1_000_000_000
MAX_SPAN_S = 3600  # The original lag estimator allocates a 5 ms interpolation grid.


def namespace(name):
    if not re.fullmatch(r"/?[A-Za-z_][A-Za-z_0-9]*(?:/[A-Za-z_][A-Za-z_0-9]*)*", name):
        raise ValueError("expected a non-root namespace")
    return "/" + name.lstrip("/")


def storage(path):
    if path.is_dir():
        meta = yaml.safe_load((path / "metadata.yaml").read_text(encoding="utf-8"))
        kind = meta["rosbag2_bagfile_information"]["storage_identifier"]
    else:
        kind = {".db3": "sqlite3", ".mcap": "mcap"}.get(path.suffix)
    if kind not in ("sqlite3", "mcap"):
        raise ValueError("expected a SQLite3 or MCAP rosbag2 recording")
    return kind


def records(path, ns):
    reader = bags.SequentialReader()
    reader.open(bags.StorageOptions(uri=str(path), storage_id=storage(path)),
                bags.ConverterOptions("", ""))
    names = {ns + "/" + key: key for key in TOPICS}
    selected = {}
    for meta in reader.get_all_topics_and_types():
        if meta.name not in names:
            continue
        key = names[meta.name]
        cls = TOPICS[key]
        expected = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
        if meta.type != expected or meta.serialization_format != "cdr" or meta.name in selected:
            raise ValueError(f"expected one {expected} CDR stream on {meta.name}")
        selected[meta.name] = key
    missing = REQUIRED.keys() - set(selected.values())
    if missing:
        raise ValueError("missing required topics: " + ", ".join(sorted(missing)))
    reader.set_filter(bags.StorageFilter(topics=list(selected)))
    while reader.has_next():
        name, raw, receipt = reader.read_next()
        if name in selected:
            key = selected[name]
            yield key, deserialize_message(raw, TOPICS[key]), receipt


def unpack(key, msg, receipt):
    if not isinstance(receipt, int) or receipt <= 0:
        raise ValueError("invalid_receive_time")
    if key.endswith("_pos") or key == MODE:
        stamp = msg.header.stamp
        t = stamp.sec * NS_PER_SEC + stamp.nanosec
        if stamp.nanosec >= NS_PER_SEC or not 0 < t <= receipt:
            raise ValueError("invalid_header_time")
        if key == MODE:
            return t, msg.run, msg.mode, msg.status
        names = [key[:-4] + "_" + joint + "_joint" for joint in metrics.JOINTS]
        if len(msg.name) != 3 or set(names) != set(msg.name):
            raise ValueError("joint_names")
        if (len(msg.position) != 3 or len(msg.velocity) not in (0, 3) or len(msg.effort) not in (0, 3)
                or not all(map(math.isfinite, (*msg.position, *msg.velocity, *msg.effort)))):
            raise ValueError("joint_values")
        return t, receipt, *(msg.position[msg.name.index(n)] for n in names)
    if key.endswith("_des"):
        d = msg.data
        if (msg.layout.data_offset or len(d) != 10 or d[0] not in (0.0, 1.0)
                or not all(map(math.isfinite, d))):
            raise ValueError("invalid_target")
        return receipt, *d[:4]
    values = [v for vector in (msg.linear, msg.angular) for v in (vector.x, vector.y, vector.z)]
    if not all(map(math.isfinite, values)):
        raise ValueError("invalid_twist")
    return receipt, msg.linear.x, msg.linear.y, msg.angular.z


def collect(source):
    rows = {key: [] for key in TOPICS}
    dropped = {key: Counter() for key in TOPICS}
    for key, msg, receipt in source:
        stream = rows[key]
        try:
            row = unpack(key, msg, receipt)
        except ValueError as error:
            dropped[key][str(error)] += 1
            continue
        if stream and row[0] <= stream[-1][0]:
            dropped[key]["duplicate_or_reordered"] += 1
            continue
        stream.append(row)
    return rows, {key: dict(counts) for key, counts in dropped.items() if counts}


def overlap(rows):
    missing = [key for key in REQUIRED if len(rows[key]) < 2]
    if missing:
        raise ValueError("insufficient valid samples: " + ", ".join(missing))
    starts = [rows[key][0][0] for key in REQUIRED]
    ends = [rows[key][-1][0] for key in REQUIRED]
    if max(ends) - min(starts) > MAX_SPAN_S * NS_PER_SEC:
        raise ValueError(f"joint recording span exceeds {MAX_SPAN_S} s")
    start, end = max(starts), min(ends)
    if start >= end:
        raise ValueError("no overlap across all twelve joint streams")
    if any(sum(start <= row[0] <= end for row in rows[key]) < 2 for key in REQUIRED):
        raise ValueError("insufficient joint coverage inside overlap")
    return start, end


def tracking(data, leg, duration):
    commands = data["des"][leg]
    # Never fit across a power-off instruction. Use the longest enabled run
    # in the 12-stream overlap, not the placeholder angles from power-off frames.
    enabled = (commands[:, 1] == 1) & (commands[:, 0] >= 0) & (commands[:, 0] <= duration)
    edges = np.flatnonzero(np.diff(np.r_[False, enabled, False]))
    windows = [(commands[a, 0], commands[b-1, 0]) for a, b in edges.reshape(-1, 2)]
    if not windows:
        return None
    start, end = max(windows, key=lambda pair: pair[1] - pair[0])
    joints = {}
    for index, name in enumerate(metrics.JOINTS):
        values = metrics.joint_metrics(data, leg, index, start, np.nextafter(end, np.inf))
        if values is None:
            return None
        # Guard settings cannot be inferred from these topics. Never emit the
        # old clip estimate, guard-dependent jump count, or private sample arrays.
        result = {k: values[k] for k in ("n_des", "n_fb", "lag_ms", "corr", "err_mean_deg",
                                         "err_rms_deg", "errlag_rms_deg", "errlag_p95_deg")}
        for key in ("vcmd_p95", "vcmd_max", "vfb_p95", "vfb_max"):
            result[key + "_rad_s"] = values[key]
        joints[name] = result
    return {"start_s": start, "end_s": end, "joints": joints}


def analyze(source, ns):
    rows, dropped = collect(source)
    start, end = overlap(rows)
    duration = (end - start) / NS_PER_SEC

    def seconds(t):
        return (t - start) / NS_PER_SEC

    legs = {}
    for leg in metrics.LEGS:
        pos = np.array([(seconds(t), seconds(r), *q) for t, r, *q in rows[leg + "_pos"]])
        des = np.array([(seconds(t), *d) for t, *d in rows[leg + "_des"]])
        data = {"pos": {leg: pos}, "des": {leg: des}}
        legs[leg] = dict(feedback_count=len(pos), target_count=len(des),
                         feedback=metrics.interval_stats(pos[:, 0]),
                         target=metrics.interval_stats(des[:, 0]),
                         receipt_delay_p95_ms=metrics.pct((pos[:, 1] - pos[:, 0]) * 1e3, 95),
                         off_count=int(np.sum(des[:, 1] == 0)),
                         tracking=tracking(data, leg, duration))
    commands = rows["cmd_vel"]
    velocity = None
    if commands:
        velocity = dict(count=len(commands),
                        timing=metrics.interval_stats(np.array([seconds(c[0]) for c in commands])),
                        max_linear_xy_m_s=max(math.hypot(c[1], c[2]) for c in commands),
                        max_abs_yaw_rad_s=max(abs(c[3]) for c in commands))
    segments = []
    for t, run, mode, status in rows[MODE]:
        if segments:
            prev = segments[-1]
            if (run, mode, status) == (prev["run"], prev["mode"], prev["status"]):
                continue
            prev["end_s"] = seconds(t)
        segments.append(dict(run=run, mode=mode, status=status, start_s=seconds(t), end_s=None))
    return metrics.scrub_nan(dict(namespace=ns, overlap_start_ns=start, overlap_end_ns=end,
                                   overlap_s=duration, gap_threshold_ms=metrics.GAP_S * 1000,
                                   dropped=dropped, legs=legs, cmd_vel=velocity,
                                   mode_segments=segments or None))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--namespace", required=True)
    args = parser.parse_args()
    try:
        ns = namespace(args.namespace)
        result = analyze(records(args.bag.expanduser().resolve(strict=True), ns), ns)
        print(json.dumps(result, allow_nan=False))
    except (OSError, RuntimeError, ValueError, TypeError, KeyError, OverflowError, yaml.YAMLError) as error:
        print(f"motion_diag_analyze: {error}", file=sys.stderr)
        return 1
    return 0
