"""Replay only the actual_* samples from a 43-column servo trace CSV."""
import csv
import math
from pathlib import Path
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState

from .model import NAMES, guard, in_limits, local_only

HEADER = ["frame", "time_s", "stage", "vx", "vy", "vz", "wz"] + [
    f"{kind}_{name}" for kind in ("target", "actual") for name in NAMES]
STAGES = {"initialize", "forward", "settle", "right", "rotate"}


def load_trace(path):
    # Validate the entire trace before the first message, including unused targets.
    samples = []
    with Path(path).expanduser().open(encoding="utf-8", newline="") as stream:
        rows = csv.reader(stream, strict=True)
        if next(rows, None) != HEADER:
            raise ValueError("expected the 43-column servo trace CSV header")
        for frame, row in enumerate(rows):
            if len(row) != len(HEADER) or row[0] != str(frame) or row[2] not in STAGES:
                raise ValueError(f"invalid columns, frame or stage at frame {frame}")
            elapsed = float(row[1])
            values = list(map(float, row[3:]))
            if not math.isfinite(elapsed) or not all(map(math.isfinite, values)):
                raise ValueError(f"non-finite value at frame {frame}")
            if ((not samples and elapsed != 0) or (samples and elapsed <= samples[-1][0])
                    or (frame > 1 and elapsed != frame * samples[1][0])):
                raise ValueError(f"invalid recording time at frame {frame}")
            targets, actual = values[4:22], values[22:]
            if not in_limits(targets) or not in_limits(actual):
                raise ValueError(f"joint outside original URDF limits at frame {frame}")
            samples.append((elapsed, actual))
    if not samples:
        raise ValueError("no frames in servo trace")
    return samples


def replay(node):
    guard(node, ["joint_states"])
    samples = load_trace(node.declare_parameter("trace", "").value)
    output = node.create_publisher(JointState, "joint_states", 10)
    # The launch file starts robot_state_publisher too. Allow a separate observer
    # to complete DDS discovery before the first sample of a short recording.
    deadline = time.monotonic() + 8.0
    while rclpy.ok() and output.get_subscription_count() < 2 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    start = time.monotonic()
    msg = JointState(name=list(NAMES))
    for elapsed, actual in samples:
        while rclpy.ok():
            delay = start + elapsed - time.monotonic()
            if delay <= 0:
                break
            rclpy.spin_once(node, timeout_sec=min(delay, 0.1))
        if not rclpy.ok():
            return
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.position = actual
        output.publish(msg)
    node.get_logger().info(f"Replayed {len(samples)} recorded Isaac Gym frames")


def main():
    local_only()
    rclpy.init()
    node = rclpy.create_node("isaac_replay", namespace="/hexapod_sim/isaac")
    try:
        replay(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
