"""Local Gazebo Transport ↔ ROS bridge with one optional validated ROS input."""
from collections import deque
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time
import uuid

import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState

from .model import DESCRIPTION, NAMES, guard, local_only, offsets, original
from .world import COMMAND, FEEDBACK, make_world


def stop_server(server):
    for sig, timeout in ((signal.SIGINT, 3), (signal.SIGTERM, 1), (signal.SIGKILL, 1)):
        if server.poll() is not None:
            return
        try:
            os.killpg(server.pid, sig)
            server.wait(timeout=timeout)
            return
        except ProcessLookupError:
            server.wait()
            return
        except subprocess.TimeoutExpired:
            continue
    raise RuntimeError("could not stop Gazebo")


def feedback(model):
    msg = JointState()
    for joint in model.joint:
        if not joint.HasField("axis1"):
            raise ValueError(f"missing axis for {joint.name}")
        msg.name.append(joint.name)
        msg.position.append(joint.axis1.position)
        msg.velocity.append(joint.axis1.velocity)
        msg.effort.append(joint.axis1.force)
    position, velocity, effort = original(msg)
    return JointState(name=list(NAMES), position=position, velocity=velocity, effort=effort)


def run(node, folder):
    guard(node, ["joint_states", "joint_commands"])
    enabled = node.declare_parameter("enable_commands", False).value
    # Set before loading Gazebo Transport. Only this runner and its child share the partition.
    os.environ.update(GZ_PARTITION="hexapod_" + uuid.uuid4().hex, GZ_IP="127.0.0.1",
                      GZ_HOMEDIR=str(folder), GZ_SIM_RESOURCE_PATH=str(DESCRIPTION.parent))
    os.environ.pop("GZ_RELAY", None)
    if not shutil.which("gz"):
        raise RuntimeError("Gazebo Harmonic CLI (gz) is required only for gazebo_runner")
    try:
        from gz.transport13 import Node
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.double_pb2 import Double
        path = make_world(folder)
    except ImportError as error:
        raise RuntimeError("gazebo_runner requires Gazebo Harmonic Python bindings "
                           "(gz.transport13, gz.msgs10), NumPy and SciPy") from error
    transport = Node()
    # Transport dispatches on a background thread. Keep only the latest state.
    latest = deque(maxlen=1)
    if not transport.subscribe(Model, FEEDBACK, latest.append):
        raise RuntimeError("could not subscribe to Gazebo joint feedback")
    output = node.create_publisher(JointState, "joint_states", 10)
    if enabled:
        targets = [transport.advertise(COMMAND + key, Double) for key in NAMES]
        previous = 0

        def command(msg):
            nonlocal previous
            try:
                stamp, values = offsets(msg, node.get_clock().now().nanoseconds, previous)
            except ValueError as error:
                node.get_logger().warning(str(error), throttle_duration_sec=1.0)
                return
            if not all(target.has_connections() for target in targets):
                node.get_logger().warning("Gazebo controllers not ready", throttle_duration_sec=1.0)
                return
            previous = stamp
            for target, value in zip(targets, values):
                target.publish(Double(data=value))

        node.create_subscription(JointState, "joint_commands", command, 1)
    server = subprocess.Popen(["gz", "sim", "-s", "-r", str(path)], start_new_session=True)
    try:
        deadline = time.monotonic() + 20
        while rclpy.ok():
            if server.poll() is not None:
                raise RuntimeError(f"Gazebo exited unexpectedly ({server.returncode})")
            if latest:
                state = feedback(latest.pop())
                state.header.stamp = node.get_clock().now().to_msg()
                output.publish(state)
                deadline = time.monotonic() + 20
            elif time.monotonic() > deadline:
                raise RuntimeError("no Gazebo joint feedback for 20 s")
            rclpy.spin_once(node, timeout_sec=1.0 / 60)
    finally:
        stop_server(server)
        transport.unsubscribe(FEEDBACK)


def main():
    local_only()
    rclpy.init()
    node = rclpy.create_node("gazebo_runner", namespace="/hexapod_sim/gazebo")
    try:
        with tempfile.TemporaryDirectory(prefix="hexapod_gz_") as folder:
            run(node, Path(folder).resolve())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
