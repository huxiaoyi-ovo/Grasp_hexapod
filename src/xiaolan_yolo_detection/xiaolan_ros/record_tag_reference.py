"""Read-only AprilTag teach-in. Print reviewable fields without modifying parameters."""
import math
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from xiaolan_yolo_detection.msg import TagDetection

TOPIC = "xiaolan/tag_detections"
FRAME = "camera_color_optical_frame"


def tag_yaw(q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-6:
        return None
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    # Tag x axis in the camera frame. Same out-of-plane bound as tag_guidance.h.
    r00 = 1.0 - 2.0 * (y*y + z*z)
    r10 = 2.0 * (x*y + z*w)
    r20 = 2.0 * (x*z - y*w)
    if abs(r10) > 0.5:
        return None
    return math.atan2(r20, r00)


def sample(msg, now_ns, last_ns, tag_id=255, frame=FRAME, max_age_s=0.25):
    ts = msg.header.stamp
    stamp = ts.sec * 10**9 + ts.nanosec
    p = msg.pose.position
    if (msg.id != tag_id or msg.header.frame_id != frame or ts.nanosec >= 10**9
            or stamp <= last_ns or not 0 <= now_ns - stamp <= max_age_s * 1e9
            or not 0.0 <= msg.reprojection_error_px <= 2.0
            or not all(map(math.isfinite, (p.x, p.y, p.z))) or p.z <= 0.0):
        return None
    yaw = tag_yaw(msg.pose.orientation)
    return None if yaw is None else (stamp, (p.x, p.z, yaw))


def reference(samples, offset, overshoot):
    if not samples or not all(math.isfinite(v) and v >= 0.0 for v in (offset, overshoot)):
        raise ValueError("need valid samples and non-negative finite offset and overshoot")
    n = len(samples)
    xs, zs, yaws = zip(*samples)
    x, z = math.fsum(xs) / n, math.fsum(zs) / n
    yaw = math.atan2(math.fsum(map(math.sin, yaws)), math.fsum(map(math.cos, yaws)))
    depth = z - offset
    if depth <= overshoot or float(f"{depth:.4f}") <= overshoot:
        raise ValueError("tag_p0_z_m must exceed tag_final_overshoot_m after back-off")

    def std(diffs):
        return math.hypot(*diffs) / math.sqrt(n - 1) if n > 1 else 0.0

    sx = std(v - x for v in xs)
    sz = std(v - z for v in zs)
    syaw = std(math.atan2(math.sin(v - yaw), math.cos(v - yaw)) for v in yaws)
    return (x, depth, yaw), (sx, sz, syaw)


def collect(node):
    tag_id = node.declare_parameter("tag_id", 255).value
    count = node.declare_parameter("samples", 30).value
    frame = node.declare_parameter("frame", FRAME).value
    age = node.declare_parameter("max_age_s", 0.25).value
    timeout = node.declare_parameter("timeout_s", 30.0).value
    offset = node.declare_parameter("offset_from_p0_m", 0.0).value
    overshoot = node.declare_parameter("tag_final_overshoot_m", 0.01).value
    if (tag_id < 0 or count < 1 or not frame.strip()
            or not all(math.isfinite(v) and v > 0 for v in (age, timeout))
            or not all(math.isfinite(v) and v >= 0 for v in (offset, overshoot))):
        raise ValueError("invalid tag, sample count, frame, time limit or distance")
    ns = node.get_namespace()
    if ns == "/" or node.resolve_topic_name(TOPIC) != ns + "/" + TOPIC:
        raise ValueError("use xiaolan/tag_detections in the current dedicated namespace")
    samples = []
    last_ns = 0

    def receive(msg):
        nonlocal last_ns
        item = sample(msg, node.get_clock().now().nanoseconds, last_ns, tag_id, frame, age)
        if item is not None:
            last_ns, values = item
            samples.append(values)

    node.create_subscription(TagDetection, TOPIC, receive, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    while rclpy.ok() and len(samples) < count:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        rclpy.spin_once(node, timeout_sec=min(0.05, remaining))
    if len(samples) != count:
        raise ValueError(f"only {len(samples)}/{count} fresh detections of id {tag_id} on {ns}/{TOPIC}")
    (x, depth, yaw), (sx, sz, syaw) = reference(samples, offset, overshoot)
    print(f"# {count} samples of tag {tag_id} in {frame}, back-off {offset:.4f} m")
    print(f"# std x={sx:.4f} m  z={sz:.4f} m  yaw={syaw:.4f} rad  taught z={depth + offset:.4f} m")
    if syaw > 0.0087:
        print(f"# warning: large yaw spread {math.degrees(syaw):.2f} deg, consider re-teaching")
    print(f"tag_ref_x_m: {x:.4f}\ntag_p0_z_m: {depth:.4f}\ntag_ref_yaw_rad: {yaw:.4f}")


def main():
    rclpy.init()
    node = rclpy.create_node("record_tag_reference", namespace="/hexapod_sim")
    try:
        collect(node)
    except (ValueError, OverflowError) as error:
        print(str(error), file=sys.stderr)
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
