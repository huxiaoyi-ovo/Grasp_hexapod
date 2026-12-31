"""AprilTag 36h11 pose in the source camera optical frame."""

from time import monotonic_ns

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo

from xiaolan_yolo_detection.msg import TagDetection
from .camera import Cache, fresh, intrinsics, pixels, quaternion, stamp_ns


class AprilTag:
    def __init__(self, tag_id=255, size=.05):
        if not np.isfinite(size) or size <= 0:
            raise ValueError('invalid tag size')
        self.tag_id = tag_id
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            self.detect = cv2.aruco.ArucoDetector(self.dictionary).detectMarkers
        else:
            self.detect = lambda image: cv2.aruco.detectMarkers(image, self.dictionary)
        # Top-left clockwise, tag +y up and +z out of the printed face.
        self.xyz = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]],
                            dtype=float) * size / 2

    def solve(self, uv, k, d):
        ok, rvec, t = cv2.solvePnP(self.xyz, uv, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        rotation = cv2.Rodrigues(rvec)[0]
        points = rotation @ self.xyz.T + t
        if not np.isfinite(points).all() or points[2].min() <= 0:
            return None
        projected = cv2.projectPoints(self.xyz, rvec, t, k, d)[0].reshape(-1, 2)
        error = float(np.linalg.norm(projected - uv, axis=1).max())
        if not np.isfinite(error) or error > 2:
            return None
        return t.ravel(), quaternion(rotation), error

    def find(self, rgb, k, d):
        corners, ids, _ = self.detect(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        if ids is not None:
            for marker, uv in zip(ids.flatten(), corners):
                if marker == self.tag_id:
                    return self.solve(uv.reshape(4, 2).astype(float), k, d)
        return None


class Tag(Node):
    PERIOD_NS = 10_000_000

    def __init__(self):
        super().__init__('xiaolan_tag_node')
        self.tag = AprilTag(self.declare_parameter('tag_id', 255).value,
                            self.declare_parameter('tag_size_m', .05).value)
        self.info, self.pending = Cache(), None
        self._last_stamp = self._next_process_ns = 0
        self.out = self.create_publisher(TagDetection, 'xiaolan/tag_detections', 5)
        self.create_subscription(CameraInfo, 'camera/color/camera_info', self.receive_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/color/image_raw', self.receive, qos_profile_sensor_data)
        self.create_timer(self.PERIOD_NS / 1e9, self.process)

    def receive_info(self, info):
        self.info.add(info)
        self.process(exact_only=True)

    def receive(self, image):
        stamp = stamp_ns(image)
        if stamp <= self._last_stamp or not fresh(self, image):
            return
        self._last_stamp = stamp
        self.pending = image
        self.process(exact_only=True)

    def process(self, *, exact_only=False):
        msg = self.pending
        if msg is None or not fresh(self, msg):
            self.pending = None
            return
        now = monotonic_ns()
        if now < self._next_process_ns:
            return
        # Keep Cache.near's priority. Only the timer may use a nearby calibration.
        info = self.info.near(msg, static=True)
        if info is None or (exact_only and stamp_ns(info) not in (0, stamp_ns(msg))):
            return
        self.pending = None
        self._next_process_ns = now + self.PERIOD_NS
        try:
            k = intrinsics(info, msg.header.frame_id, msg.width, msg.height)
            if msg.encoding not in ('rgb8', 'bgr8') or not np.isfinite(info.d).all():
                return
            if info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
                return
            result = self.tag.find(pixels(msg), k, np.asarray(info.d) if info.d else None)
        except (ValueError, cv2.error):
            return
        if result and fresh(self, msg):
            pos, quat, error = result
            out = TagDetection(header=msg.header, id=self.tag.tag_id, reprojection_error_px=error)
            p, q = out.pose.position, out.pose.orientation
            p.x, p.y, p.z = map(float, pos)
            q.x, q.y, q.z, q.w = map(float, quat)
            self.out.publish(out)
