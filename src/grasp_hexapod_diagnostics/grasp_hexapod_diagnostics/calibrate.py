"""Bounded, read-only observation of one existing six-leg ROS 2 instance."""
import argparse
from collections import Counter
from functools import partial
import json
import math
import os
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
from grasp_hexapod_bringup.common import local_environment
from grasp_hexapod_sensors.common import IMU, imu_valid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from xiaolan_ros.record_tag_reference import FRAME, TOPIC as TAG, reference, sample
from xiaolan_yolo_detection.msg import PerceptionStatus as Status, TagDetection, XiaolanTarget

from .analyze import metrics, namespace

STATUS = 'xiaolan/perception_status'
TARGET = 'xiaolan/target'
LEGS = {leg + '_pos': {f'{leg}_{joint}_joint' for joint in metrics.JOINTS}
        for leg in metrics.LEGS}
TOPICS = {**dict.fromkeys(LEGS, JointState), STATUS: Status, TAG: TagDetection,
          IMU: Imu, TARGET: XiaolanTarget}
STATES = ('WAITING', 'NO_TARGET', 'TARGET_VALID', 'TARGET_PENDING', 'FAULT')
NS = 1_000_000_000


def stand_pose():
    path = Path(get_package_share_directory('grasp_hexapod_simulation')) / 'stand.json'
    stand = json.loads(path.read_text())
    if set(stand) != set.union(*LEGS.values()) or not all(map(math.isfinite, stand.values())):
        raise ValueError('invalid installed stand.json')
    return stand


def stamp_ns(ts):
    return ts.sec * NS + ts.nanosec if ts.sec >= 0 and 0 <= ts.nanosec < NS else 0


def measurement(topic, msg, now_ns, last_ns, stand, tag_id):
    frame = msg.header.frame_id
    if topic in LEGS:
        if frame or len(msg.name) != 3 or set(msg.name) != LEGS[topic]:
            raise ValueError('joint_names_or_frame')
        if (len(msg.position) != 3 or any(len(v) not in (0, 3) for v in (msg.velocity, msg.effort))
                or not all(map(math.isfinite, (*msg.position, *msg.velocity, *msg.effort)))):
            raise ValueError('invalid_joint_data')
        return max(abs(v - stand[name]) for name, v in zip(msg.name, msg.position))
    if topic == IMU:
        if (frame not in ('imu', 'imu_link') or not imu_valid(msg)
                or not all(map(math.isfinite, (*msg.angular_velocity_covariance,
                                               *msg.linear_acceleration_covariance)))):
            raise ValueError('invalid_imu')
        q = msg.orientation
        return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    if frame != FRAME:
        raise ValueError('wrong_optical_frame')
    if topic == TAG:
        result = sample(msg, now_ns, last_ns, tag_id)
        if result is None:
            raise ValueError('wrong_tag_id' if msg.id != tag_id else 'invalid_tag_pose')
        return result[1]
    if topic == TARGET:
        if not msg.detected:
            raise ValueError('not_detected')
        if msg.z_target <= 0 or not all(map(math.isfinite, (msg.x_target, msg.z_target, msg.area))):
            raise ValueError('invalid_target')
        return msg.x_target, msg.z_target

    if msg.state not in (Status.TARGET_VALID, Status.NO_TARGET):
        raise ValueError(STATES[msg.state] if msg.state < len(STATES) else 'invalid_state')
    rgb, depth = stamp_ns(msg.rgb_stamp), stamp_ns(msg.depth_stamp)
    rates = (msg.detection_hz, msg.depth_hz, msg.target_hz, msg.inference_ms)
    if (not all(math.isfinite(x) and x >= 0 for x in rates) or max(rgb, depth) > now_ns
            or min(rgb, depth) != stamp_ns(msg.header.stamp)):
        raise ValueError('invalid_status')
    return msg.state, msg.reason, rgb, depth, msg.inference_ms


class Stream:
    def __init__(self, topic):
        self.topic = topic
        self.age = .30 if topic in LEGS else (.20 if topic == IMU else .25)
        self.stamp = self.count = 0
        self.received = None
        self.error = 'missing'
        self.dropped = Counter()
        self.values = []

    def stale(self, now_ns, steady):
        return (self.received is None or not 0 <= now_ns - self.stamp <= self.age * NS
                or not 0 <= steady - self.received <= self.age)

    def receive(self, msg, now_ns, steady, stand, tag_id):
        ts = stamp_ns(msg.header.stamp)
        try:
            if self.topic == STATUS and msg.state == Status.FAULT:
                raise ValueError('FAULT')
            if not ts or not 0 <= now_ns - ts <= self.age * NS:
                raise ValueError('invalid_or_expired_stamp')
            if ts < self.stamp:
                raise ValueError('out_of_order')
            if ts == self.stamp and self.topic != STATUS:
                raise ValueError('duplicate')
            value = measurement(self.topic, msg, now_ns, self.stamp, stand, tag_id)
            if ts == self.stamp:
                # The producer's watchdog repeats the last status with updated rates.
                # A heartbeat cannot refresh, repair or replace a measurement.
                if not self.error and self.values[-1] == value:
                    self.dropped['heartbeat'] += 1
                    return
                raise ValueError('conflicting_duplicate')
        except ValueError as exc:
            self.error = str(exc)
            self.dropped[self.error] += 1
            self.values.clear()
            if self.stamp < ts <= now_ns:
                self.stamp = ts
            return
        if self.stale(now_ns, steady):
            self.values.clear()
        self.values.append(value)
        self.count += 1
        self.error = None
        self.stamp, self.received = ts, steady

    def report(self, now_ns, steady, elapsed):
        rate = self.count / elapsed
        reason = self.error
        if not reason and self.stale(now_ns, steady):
            reason = 'stale'
        if not reason and rate <= 1.:
            reason = 'rate_at_or_below_1_hz'
        return dict(required=self.topic not in (IMU, TARGET), valid_samples=self.count,
                    valid_hz=rate, current_samples=len(self.values) if not reason else 0,
                    dropped=dict(self.dropped), valid=not reason, reason=reason)


def report(streams, now_ns, steady, elapsed, instance, tag_id):
    topics = {key: stream.report(now_ns, steady, elapsed) for key, stream in streams.items()}

    def current(key):
        return streams[key].values if topics[key]['valid'] else []

    result = dict(namespace=instance, observation_s=elapsed, topics=topics, tag_id=tag_id,
                  observation_only=True, perception_state=None, max_stand_error_rad=None,
                  target_mean_m=None, imu_yaw_change_deg=None, tag=None)
    if all(current(key) for key in LEGS):
        stamps = [streams[key].stamp for key in LEGS]
        if max(stamps) - min(stamps) > .20 * NS:
            result['stance_reason'] = 'joint_stamp_skew'
        else:
            result['max_stand_error_rad'] = max(current(key)[-1] for key in LEGS)
    if current(STATUS):
        result['perception_state'] = STATES[current(STATUS)[-1][0]]
    if current(TARGET) and result['perception_state'] == 'TARGET_VALID':
        rows = current(TARGET)
        result['target_mean_m'] = dict(zip(('x', 'z'), (math.fsum(v)/len(rows) for v in zip(*rows))))
    if len(current(IMU)) > 1:
        delta = current(IMU)[-1] - current(IMU)[0]
        result['imu_yaw_change_deg'] = math.degrees(math.atan2(math.sin(delta), math.cos(delta)))
    if current(TAG):
        try:
            mean, std = reference(current(TAG), 0., 0.)
            if not all(map(math.isfinite, (*mean, *std))):
                raise ValueError('non-finite statistics')
            names = ('x_m', 'z_m', 'yaw_rad')
            result['tag'] = dict(mean=dict(zip(names, mean)),
                                 sample_std=dict(zip(names, std)) if len(current(TAG)) > 1 else None)
        except (OverflowError, ValueError):
            topics[TAG].update(valid=False, reason='invalid_tag_statistics', current_samples=0)
    result['required_inputs_ok'] = (result['max_stand_error_rad'] is not None and
                                    all(t['valid'] for t in topics.values() if t['required']))
    return result


def observe(node, args):
    stand = stand_pose()
    streams = {key: Stream(key) for key in TOPICS}

    unseen = set(TOPICS)
    discovering = True

    def receive(topic, msg):
        now_ns = node.get_clock().now().nanoseconds
        stream = streams[topic]
        if discovering:
            # Arrival alone establishes discovery, even for FAULT or no target.
            # Retain no measurement, count, rate or freshness from this phase.
            unseen.discard(topic)
            stamp = stamp_ns(msg.header.stamp)
            if stream.stamp < stamp <= now_ns:
                stream.stamp = stamp
            return
        stream.receive(msg, now_ns, time.monotonic(), stand, args.tag_id)

    for key, cls in TOPICS.items():
        if node.resolve_topic_name(key) != args.namespace + '/' + key:
            raise ValueError('unexpected topic remapping')
        node.create_subscription(cls, key, partial(receive, key), qos_profile_sensor_data)
    discovery_start = time.monotonic()
    while unseen and rclpy.ok():
        remaining = discovery_start + args.discovery_timeout - time.monotonic()
        if remaining <= 0:
            break
        rclpy.spin_once(node, timeout_sec=min(.05, remaining))
    # Reject queued pre-window data even if a topic was discovered too late
    # to have a high-water mark yet. A repeated status can never seed a window.
    floor_ns = node.get_clock().now().nanoseconds
    for stream in streams.values():
        stream.stamp = max(stream.stamp, floor_ns)
    discovering = False
    start = time.monotonic()
    while rclpy.ok():
        remaining = start + args.duration - time.monotonic()
        if remaining <= 0:
            end = time.monotonic()
            result = report(streams, node.get_clock().now().nanoseconds, end,
                            end - start, args.namespace, args.tag_id)
            result.update(discovery_s=start - discovery_start,
                          discovery_timeout_s=args.discovery_timeout,
                          unseen_at_start=sorted(unseen))
            return result
        rclpy.spin_once(node, timeout_sec=min(.05, remaining))
    raise ExternalShutdownException()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(allow_abbrev=False, description=__doc__)
    parser.add_argument('--namespace', type=namespace, required=True)
    parser.add_argument('--duration', type=float, default=3.)
    parser.add_argument('--discovery-timeout', type=float, default=6.)
    parser.add_argument('--tag-id', type=int, default=255)
    parser.add_argument('--local-shm', action='store_true')
    args = parser.parse_args(argv)
    if not 0 <= args.discovery_timeout <= 30:
        parser.error('expected discovery timeout in [0, 30] seconds')
    if not 0 < args.duration <= 60 or not 0 <= args.tag_id <= 586:
        parser.error('expected duration in (0, 60] seconds and tag id in [0, 586]')
    return args


def main():
    args = parse_args()
    for key in ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY',
                'ROS_AUTOMATIC_DISCOVERY_RANGE'):
        os.environ.pop(key, None)
    os.environ.update(local_environment(args.local_shm))
    rclpy.init(args=[])
    node = None
    try:
        node = rclpy.create_node('hw_calibrate', namespace=args.namespace, use_global_arguments=False,
                                 start_parameter_services=False, enable_rosout=False)
        result = observe(node, args)
        print(json.dumps(result, indent=2, allow_nan=False))
        return 0 if result['required_inputs_ok'] else 1
    except (KeyboardInterrupt, ExternalShutdownException, ValueError, OSError) as exc:
        print(f'observation failed: {exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
