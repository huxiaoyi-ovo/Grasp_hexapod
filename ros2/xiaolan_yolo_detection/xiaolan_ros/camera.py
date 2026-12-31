"""Shared ROS 2 image, stamp and optical-frame conversions without cv_bridge."""

from collections import deque

import numpy as np
from rclpy.time import Time


def stamp_ns(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def fresh(node, msg, seconds=.25):
    stamp = stamp_ns(msg)
    return stamp > 0 and -50_000_000 <= node.get_clock().now().nanoseconds - stamp <= seconds * 1e9


def pixels(msg):
    """View possibly padded sensor_msgs/Image data. Return native byte order and RGB."""
    encoding = msg.encoding
    dtype = {'mono8': 'u1', '8UC1': 'u1', 'rgb8': 'u1', 'bgr8': 'u1',
             '16UC1': 'u2', '32FC1': 'f4'}.get(encoding)
    if not dtype:
        raise ValueError('UNSUPPORTED_ENCODING')
    dt = np.dtype(('>' if msg.is_bigendian else '<') + dtype)
    channels = 3 if encoding in ('rgb8', 'bgr8') else 1
    width, height = msg.width, msg.height
    if (not width or not height or msg.step < width * channels * dt.itemsize
            or len(msg.data) != msg.step * height):
        raise ValueError('INVALID_IMAGE_LAYOUT')
    image = np.ndarray((height, width, channels), dtype=dt, buffer=msg.data,
                       strides=(msg.step, channels * dt.itemsize, dt.itemsize))
    if channels == 3:
        return image if encoding == 'rgb8' else image[:, :, ::-1]
    return image[:, :, 0].astype(dt.newbyteorder('='), copy=False)


def intrinsics(info, frame, width, height):
    if info is None or not frame or (info.header.frame_id, info.width, info.height) != (
            frame, width, height):
        raise ValueError('CAMERA_INFO_MISMATCH')
    k = np.asarray(info.k).reshape(3, 3)
    if (not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.allclose(k[2], [0, 0, 1]) or info.binning_x > 1
            or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset):
        raise ValueError('INVALID_INTRINSICS')
    return k


class Cache:
    """Bounded sensor cache. A zero-stamped calibration may be reused as static."""

    def __init__(self, count=10):
        self.frames = deque(maxlen=count)

    def add(self, msg):
        self.frames.append(msg)

    def near(self, msg, tolerance=.025, static=False):
        stamp = stamp_ns(msg)
        matches = [m for m in self.frames if abs(stamp_ns(m) - stamp) <= tolerance * 1e9]
        if matches:
            return min(matches, key=lambda m: abs(stamp_ns(m) - stamp))
        if static:
            return next((m for m in reversed(self.frames) if stamp_ns(m) == 0), None)
        return None


def lookup(buffer, output, source, stamp):
    if not source or not output:
        raise ValueError('EMPTY_FRAME')
    matrix = _transform_matrix(buffer.lookup_transform(
        output, source, Time.from_msg(stamp)).transform)
    if not np.isfinite(matrix).all():
        raise ValueError('INVALID_TRANSFORM')
    return matrix


# Original optical transform helpers from hexapod_perception/node.py.
def _transform_matrix(transform):
    t, q = transform.translation, transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = [t.x, t.y, t.z]
    return matrix


def quaternion(rotation):
    # Stable branch-based conversion, returns ROS xyzw ordering.
    m = rotation
    trace = np.trace(m)
    if trace > 0:
        s = np.sqrt(trace + 1.0) * 2
        return np.array([(m[2,1]-m[1,2])/s, (m[0,2]-m[2,0])/s,
                         (m[1,0]-m[0,1])/s, 0.25*s])
    index = int(np.argmax(np.diag(m)))
    if index == 0:
        s = np.sqrt(1 + m[0,0] - m[1,1] - m[2,2]) * 2
        return np.array([0.25*s, (m[0,1]+m[1,0])/s,
                         (m[0,2]+m[2,0])/s, (m[2,1]-m[1,2])/s])
    if index == 1:
        s = np.sqrt(1 + m[1,1] - m[0,0] - m[2,2]) * 2
        return np.array([(m[0,1]+m[1,0])/s, 0.25*s,
                         (m[1,2]+m[2,1])/s, (m[0,2]-m[2,0])/s])
    s = np.sqrt(1 + m[2,2] - m[0,0] - m[1,1]) * 2
    return np.array([(m[0,2]+m[2,0])/s, (m[1,2]+m[2,1])/s,
                     0.25*s, (m[1,0]-m[0,1])/s])

