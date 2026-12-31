"""Run a bounded private ROS 2 mock stack and record only its 14 diagnostic streams."""
from collections import Counter
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from grasp_hexapod_bringup.common import HOLD, MODE, SWITCH, check_endpoints, local_environment
from grasp_hexapod_bringup.sequence import Feedback
from grasp_hexapod_msgs.srv import SwitchMode
import rclpy
from rclpy.serialization import serialize_message
import rosbag2_py as bags
from std_msgs.msg import String

from .analyze import TOPICS


def metadata(name, cls, index):
    msg_type = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
    fields = dict(name=name, type=msg_type, serialization_format="cdr")
    try:
        return bags.TopicMetadata(id=index, **fields)
    except TypeError:
        return bags.TopicMetadata(**fields)


def start_mock(processes, ns):
    def spawn(package, exe, name, **params):
        binary = Path(get_package_prefix(package)) / "lib" / package / exe
        cmd = [str(binary), "--ros-args", "-r", "__ns:=" + ns, "-r", "__node:=" + name]
        for key, value in params.items():
            cmd += ["-p", f"{key}:={value}"]
        processes.append(subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=sys.stderr))

    for side in ("left", "right"):
        spawn("grasp_hexapod_servo", "servo_node", "servo_" + side + "_node",
              backend="mock", side=side, enable_hardware="false")
    spawn("grasp_hexapod_bt_control", "bt_control_node", "bt_control_node",
          enable_sim_climb="false", enable_sim_dock="false", visual_guidance_enabled="false")


def shutdown_mock(processes):
    for process in processes:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
    for process in processes:
        try:
            process.wait(timeout=3.)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2.)


class Recording:
    def __init__(self, node, writer, processes):
        self.node = node
        self.writer = writer
        self.processes = processes
        self.ns = node.get_namespace()
        check_endpoints(node, [*TOPICS, HOLD], [SWITCH])
        self.counts = Counter()
        self.feedback = Feedback()
        self.status = self.walk = self.command = None
        self.last_cmd = self.last_status = None
        self.require_stream = False
        self.switch = node.create_client(SwitchMode, SWITCH)
        self.hold = node.create_publisher(String, HOLD, 2)
        self.velocity = node.create_publisher(Twist, "cmd_vel", 2)
        for index, (key, cls) in enumerate(TOPICS.items(), 1):
            writer.create_topic(metadata(self.ns + "/" + key, cls, index))
            if key != "cmd_vel":
                node.create_subscription(cls, key, lambda m, k=key: self.receive(k, m), 20)
        node.create_timer(1. / 30., self.send)

    def now(self):
        return self.node.get_clock().now().nanoseconds

    def receive(self, key, msg):
        stamp = self.now()
        if key.endswith("_pos"):
            self.feedback.accept(key[:-4], msg, stamp, time.monotonic())
        elif key == MODE:
            self.status = msg
            self.last_status = time.monotonic()
        self.writer.write(self.ns + "/" + key, serialize_message(msg), stamp)
        self.counts[key] += 1

    def send(self):
        if self.command is None:
            return
        now = time.monotonic()
        if self.last_cmd is not None and now - self.last_cmd > 0.2:
            raise RuntimeError("cmd_vel stream interrupted")
        self.last_cmd = now
        self.velocity.publish(self.command)
        self.receive("cmd_vel", self.command)

    def wait(self, seconds, until=None):
        deadline = time.monotonic() + seconds
        while True:
            if not rclpy.ok() or any(p.poll() is not None for p in self.processes):
                raise RuntimeError("mock stack stopped")
            now = time.monotonic()
            if self.require_stream and not self.feedback.ready(self.now(), now):
                raise RuntimeError("lost fresh six-leg feedback")
            if self.walk is not None and self.walk.done():
                raise RuntimeError("walk stopped unexpectedly: " + self.walk.result().message)
            if self.walk is not None and self.status and self.status.mode == "walk":
                if self.status.status != "running" or now - self.last_status > 2.0:
                    raise RuntimeError("walk is no longer running")
            if until is not None and until():
                return
            if now >= deadline:
                if until is None:
                    return
                raise RuntimeError("mock stack timed out")
            rclpy.spin_once(self.node, timeout_sec=min(0.02, deadline - now))

    def run(self, plan):
        self.wait(15., lambda: self.switch.service_is_ready() and self.hold.get_subscription_count() == 1
                  and self.velocity.get_subscription_count() == 1
                  and self.feedback.ready(self.now(), time.monotonic()))
        self.require_stream = True
        home = self.switch.call_async(SwitchMode.Request(target_mode="home"))
        self.wait(15., home.done)
        if not home.result().success:
            raise RuntimeError("home failed: " + home.result().message)
        self.command = Twist()
        self.wait(0.4)
        self.walk = self.switch.call_async(SwitchMode.Request(target_mode="walk"))
        self.wait(3., lambda: self.status is not None and self.status.mode == "walk"
                  and self.status.status == "running")
        for step in plan:
            self.command.linear.x = step["vx"]
            self.command.linear.y = step["vy"]
            self.command.angular.z = step["wz"]
            self.wait(step["dur"])
        self.command = Twist()
        self.wait(1.5)
        walk, self.walk = self.walk, None
        self.hold.publish(String(data="ABORT diagnostics complete"))
        self.wait(3., lambda: walk.done() and self.status.mode == "walk" and self.status.status == "failed")
        self.command = None
        if walk.result().success or "ABORT diagnostics complete" not in walk.result().message:
            raise RuntimeError("unexpected walk termination")
        if any(not self.counts[key] for key in TOPICS):
            raise RuntimeError("missing diagnostic streams")


def record(path, plan):
    if path.exists() or path.is_symlink() or not path.parent.is_dir():
        raise ValueError("choose a new bag directory inside an existing directory")
    path = path.absolute()
    os.environ.update(local_environment(True), RCUTILS_LOGGING_USE_STDOUT="0")
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_NAMESPACE"):
        os.environ.pop(key, None)
    ns = "/hexapod_sim/diag_" + uuid.uuid4().hex
    writer = bags.SequentialWriter()
    writer.open(bags.StorageOptions(uri=str(path), storage_id="sqlite3"), bags.ConverterOptions("", ""))
    processes = []
    rclpy.init(args=[])
    node = rclpy.create_node("motion_diag", namespace=ns, use_global_arguments=False)
    start = time.monotonic()
    try:
        session = Recording(node, writer, processes)
        start_mock(processes, ns)
        try:
            session.run(plan)
        except BaseException:
            if rclpy.ok():
                session.velocity.publish(Twist())
                session.hold.publish(String(data="ABORT diagnostic interrupted"))
            raise
        return dict(bag=str(path), namespace=ns, counts=session.counts,
                    duration_s=time.monotonic() - start)
    finally:
        shutdown_mock(processes)
        node.destroy_node()
        rclpy.try_shutdown()
        if hasattr(writer, "close"):
            writer.close()
