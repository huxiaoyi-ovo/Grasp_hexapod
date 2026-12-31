"""Match RGB detections to depth in source time and expire stale targets."""

from collections import deque
import time

import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

from xiaolan_yolo_detection.msg import PerceptionStatus as Status, XiaolanDetection, XiaolanTarget
from .camera import Cache, fresh, intrinsics, lookup, pixels, stamp_ns
from .yolo_core import StableTarget, depth_median, depth_median_sparse


def measure(det, depth, di, ci, sparse, buffer):
    if depth.encoding not in ('16UC1', '32FC1'):
        raise ValueError('UNSUPPORTED_DEPTH_ENCODING')
    color_frame, depth_frame = det.header.frame_id, depth.header.frame_id
    kd = intrinsics(di, depth_frame, depth.width, depth.height)
    kc = intrinsics(ci, color_frame, det.image_width, det.image_height)
    if not sparse:
        if ((color_frame, det.image_width, det.image_height) != (depth_frame, depth.width, depth.height)
                or not np.allclose(kd, kc, rtol=1e-4, atol=1e-3)):
            raise ValueError('NOT_COLOR_ALIGNED')
    else:
        if color_frame == depth_frame:
            raise ValueError('SPARSE_REQUIRES_DISTINCT_OPTICAL_FRAMES')
        transform = lookup(buffer, color_frame, depth_frame, depth.header.stamp)
    image = pixels(depth)
    if not det.detected:
        if det.reason != 'NO_DETECTION':
            raise ValueError(det.reason or 'INFERENCE_FAILURE')
        return None, det.reason
    x, y, w, h = box = (det.bbox_x, det.bbox_y, det.bbox_width, det.bbox_height)
    u, v = center = (det.center_u, det.center_v)
    if not (0 <= x <= u < x + w <= det.image_width and 0 <= y <= v < y + h <= det.image_height
            and 0 <= det.confidence <= 1):
        raise ValueError('INVALID_DETECTION')
    diagnostics = {}
    if sparse:
        z = depth_median_sparse(image, depth.encoding, kd, kc, transform[:3, :3],
                                transform[:3, 3], box, center, max_z=2.5, diagnostics=diagnostics)
    else:
        z = depth_median(image, depth.encoding, box, center, max_z=2.5, diagnostics=diagnostics)
    return (None if z is None else ((u - kc[0, 2]) * z / kc[0, 0], z)), diagnostics['reason']


class Target(Node):
    def __init__(self):
        super().__init__('xiaolan_target_3d_node')
        self.sparse = self.declare_parameter('sparse', False).value
        self.buffer = Buffer()
        if self.sparse:
            self.listener = TransformListener(self.buffer, self)
        self.filter = StableTarget()
        self.pending = deque(maxlen=10)
        self.depth, self.di, self.ci = Cache(), Cache(), Cache()
        self.state = Status(state=Status.WAITING, reason='WAITING')
        self.started = time.monotonic()
        self.times = {k: deque(maxlen=300) for k in ('detection', 'depth', 'target')}
        self.last_stamp = 0
        self.last_det = self.last_depth = None
        self.out = self.create_publisher(XiaolanTarget, 'xiaolan/target', 5)
        self.health = self.create_publisher(Status, 'xiaolan/perception_status', 5)
        self.create_subscription(Image, 'camera/depth/image_raw', self.receive_depth,
                                 qos_profile_sensor_data)
        for stream, cache in [('color', self.ci), ('depth', self.di)]:
            self.create_subscription(CameraInfo, f'camera/{stream}/camera_info', cache.add,
                                     qos_profile_sensor_data)
        self.create_subscription(XiaolanDetection, 'xiaolan/detection', self.receive, 5)
        self.create_timer(.01, self.process)
        self.create_timer(.1, self.watchdog)

    def receive_depth(self, depth):
        self.times['depth'].append(time.monotonic())
        self.depth.add(depth)

    def receive(self, det):
        self.times['detection'].append(time.monotonic())
        self.pending.append((det, time.monotonic()))

    def report(self, state, reason):
        self.state.state, self.state.reason = state, reason
        now = time.monotonic()
        for kind, times in self.times.items():
            while times and now - times[0] > 2:
                times.popleft()
            setattr(self.state, kind + '_hz', len(times) / min(2., max(.1, now - self.started)))
        self.health.publish(self.state)

    def fault(self, reason):
        self.filter.reset()
        out = XiaolanTarget(status='NOT_FOUND')
        if self.last_det:
            out.header = self.last_det.header
        self.out.publish(out)
        self.report(Status.FAULT, reason)

    def process(self):
        if not self.pending:
            return
        det, received = self.pending[0]
        depth = self.depth.near(det)
        di = self.di.near(depth, static=True) if depth else None
        ci = self.ci.near(det, static=True)
        if (di is None or ci is None) and time.monotonic() - received < .08:
            return
        self.pending.popleft()
        self.last_det, self.last_depth = det, depth
        self.state = Status(rgb_stamp=det.header.stamp, inference_ms=det.inference_ms)
        self.state.header.frame_id = det.header.frame_id
        if depth:
            self.state.depth_stamp = depth.header.stamp
            self.state.header.stamp = min(det, depth, key=stamp_ns).header.stamp
        if not fresh(self, det):
            return self.fault('STALE_RGB_RESULT')
        if stamp_ns(det) <= self.last_stamp:
            return self.fault('OUT_OF_ORDER_RGB')
        if stamp_ns(det) - self.last_stamp > 500_000_000:
            self.filter.reset()
        self.last_stamp = stamp_ns(det)
        if depth is None or not fresh(self, depth):
            return self.fault('NO_FRESH_SYNCHRONIZED_DEPTH')
        try:
            measurement, reason = measure(det, depth, di, ci, self.sparse, self.buffer)
        except (ValueError, OverflowError, np.linalg.LinAlgError, TransformException) as error:
            return self.fault(str(error))
        value, source, state = self.filter.update(measurement, det)
        out = XiaolanTarget(header=det.header, status='NOT_FOUND')
        if value is not None:
            if not fresh(self, source):
                return self.fault('HOLD_EXPIRED')
            out.header, out.detected = source.header, True
            out.x_target, out.z_target = map(float, value)
            for key in ('bbox_x', 'bbox_y', 'bbox_width', 'bbox_height', 'center_u', 'center_v'):
                setattr(out, key, getattr(source, key))
            out.area = float(source.bbox_width * source.bbox_height)
            out.status = 'CENTER' if abs(out.x_target) <= .03 else ('LEFT' if out.x_target < 0 else 'RIGHT')
        self.out.publish(out)
        if state == 'VALID':
            self.times['target'].append(time.monotonic())
            self.report(Status.TARGET_VALID, 'VALID_MEASURED')
        elif not det.detected:
            self.report(Status.NO_TARGET, reason)
        else:
            self.report(Status.TARGET_PENDING, state + '_' +
                        ('JUMP_REJECTED' if measurement and state != 'CONFIRMING' else reason))

    def watchdog(self):
        if self.last_det is None:
            if time.monotonic() - self.started > .5:
                return self.fault('DETECTION_STREAM_TIMEOUT')
        elif not fresh(self, self.last_det):
            return self.fault('STALE_RGB_RESULT')
        elif self.last_depth is not None and not fresh(self, self.last_depth):
            return self.fault('STALE_DEPTH_STREAM')
        elif self.filter.active and not fresh(self, self.filter.payload):
            return self.fault('HOLD_EXPIRED')
        self.report(self.state.state, self.state.reason)
