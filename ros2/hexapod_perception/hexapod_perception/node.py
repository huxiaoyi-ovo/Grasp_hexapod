"""D2C RGB-D perception. External, source-stamped class masks are the default."""

from dataclasses import replace
from functools import partial
import json
from pathlib import Path
import time

import cv2
from geometry_msgs.msg import PointStamped, PoseStamped
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from xiaolan_ros.camera import Cache, fresh, intrinsics, lookup, pixels, quaternion, stamp_ns
from xiaolan_ros.tag import AprilTag
from .geometry import estimate_relative_pose, estimate_relative_position, orient_pose_from_pixels
from .segmenter import YoloSegmenter, _largest_connected_component
from .trt_engine import NAMES, load_engine, offline

CLASSES = tuple(NAMES.values())


def external_masks(msg, color):
    """A bit per class allows front and green evidence inside the body mask."""
    if (msg.encoding not in ('mono8', '8UC1') or msg.header.frame_id != color.header.frame_id
            or (msg.width, msg.height) != (color.width, color.height)):
        raise ValueError('MASK_FRAME_OR_FORMAT')
    bits = pixels(msg)
    if np.any(bits > 15) or np.any((bits & 3) == 3) or not np.any(bits & 3):
        raise ValueError('INVALID_MASK_CLASSES')
    masks = {name: (bits & (1 << i)) != 0 for i, name in enumerate(CLASSES)}
    for name in CLASSES[:2]:
        masks[name] = _largest_connected_component(masks[name])
    return masks, {name: float(mask.any()) for name, mask in masks.items()}


def load_model(path, trusted, device, segmentation_backend='auto'):
    if segmentation_backend not in ('auto', 'tensorrt_native'):
        raise ValueError('segmentation_backend must be auto or tensorrt_native')
    if segmentation_backend == 'auto' and not path and not trusted:
        return None
    model = Path(path)
    if not trusted:
        raise ValueError('model_path requires trust_model:=true')
    if segmentation_backend == 'tensorrt_native':
        if device != 'cuda:0' or model.suffix != '.engine' or not model.is_absolute():
            raise ValueError('tensorrt_native requires an absolute .engine path and device:=cuda:0')
        from .native_segmenter import NativeSegmenter
        return NativeSegmenter(model)
    if model.suffix == '.engine':
        return load_engine(model, device, YoloSegmenter, CLASSES)
    if model.suffix != '.pt' or not model.is_file():
        raise ValueError('expected a trusted local .pt or .engine file')
    offline()
    return YoloSegmenter(str(model.resolve()), CLASSES, .15, 640, device, 2)


def latest_model_pair(node):
    """Select by measurement time, retaining newer images still waiting for a match."""
    frames = node.colors.frames
    pending, pair = [], None
    newest = node.last_stamp
    for color in frames:
        ts = stamp_ns(color)
        if ts <= node.last_stamp or not fresh(node, color):
            node.invalid('STALE_OR_OUT_OF_ORDER_RGB')
            continue
        pending.append(color)
        if ts > newest:
            depth = node.depth.near(color, .04)
            info = node.info.near(color, static=True)
            if depth is not None and info is not None:
                pair, newest = (color, depth, info), ts
    frames.clear()
    frames.extend(color for color in pending if stamp_ns(color) > newest)
    return pair


def _tag_coverage(rgb, detect):
    """Union of decoded 36h11 quads, in original image coordinates."""
    height, width = rgb.shape[:2]
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    if max(height, width) > 424:
        ratio = 424 / max(height, width)
        size = max(1, round(width * ratio)), max(1, round(height * ratio))
        gray = cv2.resize(gray, size, interpolation=cv2.INTER_AREA)
    corners, ids, _ = detect(gray)
    if ids is None or not len(ids):
        return None
    # Account for rounding on the short side and map pixel centers back to the source.
    scale = np.array([width / gray.shape[1], height / gray.shape[0]])
    coverage = np.zeros((height, width), np.uint8)
    for quad in corners:
        points = (quad.reshape(4, 2) + .5) * scale - .5
        cv2.fillConvexPoly(coverage, np.rint(points).astype(np.int32), 1)
    return coverage


def _tag_dominated(mask, coverage):
    overlap = np.count_nonzero(mask & coverage)
    return overlap > 0 and 3 * overlap >= 2 * np.count_nonzero(mask)


# Semantic evidence and heading checks for the current mask.
def _mask_bounds(mask):
    if mask is None:
        return 0, 0, 0, 0
    return cv2.boundingRect(np.asarray(mask, bool).view(np.uint8))


def _mask_center_scale(mask, bounds=None):
    x, y, w, h = bounds or _mask_bounds(mask)
    if not w or not h:
        return None, 0.0
    roi = np.asarray(mask[y:y+h, x:x+w], bool).view(np.uint8)
    moments = cv2.moments(roi, binaryImage=True)
    area = moments['m00']
    # Add the integer offset before dividing, preserving full-image pixel means.
    center = np.array([moments['m10'] + x * area, moments['m01'] + y * area]) / area
    return center, float(max(w, h))


def _feature_near_mask(detections, mask, margin_ratio=0.25, bounds=None):
    """Reject full-frame feature false positives far from Xiaolan."""
    if not detections:
        return []
    x, y, w, h = bounds or _mask_bounds(mask)
    if not w or not h:
        return []
    margin = margin_ratio * max(w, h)
    x1, x2 = x - margin, x + w - 1 + margin
    y1, y2 = y - margin, y + h - 1 + margin
    return [(point, score) for point, score in detections
            if x1 <= point[0] <= x2 and y1 <= point[1] <= y2]


def _mask_detection(mask, score):
    center, _ = _mask_center_scale(mask)
    return [] if center is None else [(center, score)]


def _mask_detections(mask, score, maximum=2):
    count, labels, stats, centers = cv2.connectedComponentsWithStats(
        np.asarray(mask, np.uint8), connectivity=8)
    indices = sorted(range(1, count), key=lambda i: stats[i, cv2.CC_STAT_AREA],
                     reverse=True)[:maximum]
    return [(centers[index], score) for index in indices
            if stats[index, cv2.CC_STAT_AREA] >= 8]


def _mask_is_complete(mask, score, minimum_score=0.5, minimum_pixels=500,
                      border_margin=8, bounds=None):
    """Require a confident body silhouette fully contained in the image."""
    if score < minimum_score or mask is None:
        return False
    x, y, w, h = bounds or _mask_bounds(mask)
    height, width = mask.shape
    return bool(w and h and x >= border_margin and y >= border_margin
                and x + w <= width - border_margin and y + h <= height - border_margin
                and np.count_nonzero(mask[y:y+h, x:x+w]) >= minimum_pixels)


def _orient_pose_like_rotation(pose, reference_rotation):
    """Resolve only the current geometric long-axis sign from prior heading."""
    if pose is None or reference_rotation is None:
        return None
    x_axis = pose.rotation[:, 0].copy()
    normal = pose.rotation[:, 2].copy()
    if np.dot(x_axis, reference_rotation[:, 0]) < 0:
        x_axis = -x_axis
    y_axis = np.cross(normal, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(y_axis, normal)
    return replace(pose, rotation=np.column_stack((x_axis, y_axis, normal)))


class PerceptionNode(Node):
    def __init__(self):
        super().__init__('hexapod_perception')
        self.segmenter = None
        try:
            self._configure()
        except BaseException:
            self.destroy_node()
            raise

    def destroy_node(self):
        try:
            close = getattr(self.segmenter, 'close', None)
            if close is not None:
                close()
        finally:
            super().destroy_node()

    def _configure(self):
        self.output_frame = self.declare_parameter('output_frame', 'base_link').value
        backend = self.declare_parameter('segmentation_backend', 'auto').value
        self._native = backend == 'tensorrt_native'
        self.segmenter = load_model(self.declare_parameter('model_path', '').value,
                                    self.declare_parameter('trust_model', False).value,
                                    self.declare_parameter('device', 'cpu').value,
                                    backend)
        self.board_class, self.xiaolan_class = CLASSES[:2]
        self.depth_stride, self.maximum_rmse, self.minimum_normal_z = 3, .035, .10
        self.front_hold_seconds = .5
        self.direction_jump_degrees, self.direction_confirmation_frames = 60., 3
        self.front_feature_confidence = self.green_feature_confidence = .15
        self.green_pair_min_separation_ratio = .12
        self.xiaolan_complete_confidence = .5
        self.xiaolan_complete_minimum_pixels = 500
        self.xiaolan_complete_border_margin = 8
        self.reset_heading()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        model = self.segmenter is not None
        self._detect_tags = AprilTag().detect if model else None
        qos = (QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
               if model else qos_profile_sensor_data)
        self.colors, self.depth = (Cache(3), Cache(3)) if model else (Cache(), Cache())
        self.info, self.masks = Cache(), Cache()
        for kind, topic, cache in [
                (Image, 'camera/color/image_raw', self.colors),
                (Image, 'camera/depth/image_raw', self.depth),
                (CameraInfo, 'camera/color/camera_info', self.info)]:
            receive = (partial(self._native_receive, cache)
                       if self._native else cache.add)
            self.create_subscription(kind, topic, receive, qos)
        if self.segmenter is None:
            self.create_subscription(Image, 'hexapod_perception/mask', self.masks.add,
                                     qos_profile_sensor_data)
        prefix = 'hexapod_perception/'
        self.board_pub = self.create_publisher(PoseStamped, prefix + 'board_pose', 5)
        self.xiaolan_pub = self.create_publisher(PoseStamped, prefix + 'xiaolan_pose', 5)
        self.board_position_pub = self.create_publisher(PointStamped, prefix + 'board_position', 5)
        self.xiaolan_position_pub = self.create_publisher(PointStamped, prefix + 'xiaolan_position', 5)
        self.status_pub = self.create_publisher(String, prefix + 'status', 5)
        self.last_stamp = 0
        self.last_update = time.monotonic()
        self.create_timer(.02, self.process)
        if self._native:
            self.get_logger().info('Native TensorRT segmentation CUDA Graph warmup complete on CUDA device 0')

    def _native_receive(self, cache, msg):
        cache.add(msg)
        if self.colors.frames and self.depth.frames and self.info.frames:
            stamp = stamp_ns(self.colors.frames[-1])
            if (stamp > self.last_stamp and stamp_ns(self.depth.frames[-1]) == stamp
                    and stamp_ns(self.info.frames[-1]) in (0, stamp)):
                self.process()

    def reset_heading(self):
        self._last_front_rotation = self._last_front_stamp = self._pending_rotation = None
        self._pending_rotation_count = 0

    def invalid(self, reason, inference_ms=None):
        self.reset_heading()
        status = {
            'frame': self.output_frame, 'reason': reason, 'board_valid': False,
            'board_position_valid': False, 'xiaolan_valid': False,
            'xiaolan_position_valid': False, 'xiaolan_yaw_valid': False}
        # NO_SEGMENT is a completed inference for the color frame just consumed.
        if reason == 'NO_SEGMENT' and self.last_stamp > 0:
            status['source_stamp_ns'] = self.last_stamp
            if inference_ms is not None:
                status['inference_ms'] = inference_ms
        self.status_pub.publish(String(data=json.dumps(status)))
        self.last_update = time.monotonic()

    def process(self):
        if time.monotonic() - self.last_update > .25:
            self.invalid('RGBD_OR_MASK_TIMEOUT')
        if self.segmenter is not None:
            pair = latest_model_pair(self)
            if pair is not None:
                self.consume(*pair, None)
            return
        while self.colors.frames:
            color = self.colors.frames[0]
            if not fresh(self, color) or stamp_ns(color) <= self.last_stamp:
                self.colors.frames.popleft()
                self.invalid('STALE_OR_OUT_OF_ORDER_RGB')
                continue
            depth = self.depth.near(color, .04)
            info = self.info.near(color, static=True)
            mask = self.masks.near(color, 0.)
            if not depth or not info or not mask:
                return
            self.colors.frames.popleft()
            self.consume(color, depth, info, mask)
            return

    def consume(self, color, depth, info, mask):
        self.last_stamp = stamp_ns(color)
        try:
            self.frame(color, depth, info, mask)
            self.last_update = time.monotonic()
        except (ValueError, TransformException, cv2.error, np.linalg.LinAlgError) as error:
            self.invalid(str(error))

    def _publish_pose(self, publisher, estimate, stamp):
        message = PoseStamped()
        message.header.stamp = stamp
        message.header.frame_id = self.output_frame
        p, q = message.pose.position, message.pose.orientation
        p.x, p.y, p.z = map(float, estimate.position)
        q.x, q.y, q.z, q.w = map(float, quaternion(estimate.rotation))
        publisher.publish(message)

    def _publish_position(self, publisher, position, stamp):
        message = PointStamped()
        message.header.stamp = stamp
        message.header.frame_id = self.output_frame
        message.point.x, message.point.y, message.point.z = map(float, position)
        publisher.publish(message)

    def _accept_direction(self, pose):
        """Suppress isolated large heading changes, including 180° flips."""
        if pose is None:
            return None
        if self._last_front_rotation is None:
            self._pending_rotation = None
            self._pending_rotation_count = 0
            return pose
        old_axis = self._last_front_rotation[:, 0]
        new_axis = pose.rotation[:, 0]
        angle = float(np.degrees(np.arccos(np.clip(np.dot(old_axis, new_axis), -1, 1))))
        if angle <= self.direction_jump_degrees:
            self._pending_rotation = None
            self._pending_rotation_count = 0
            return pose
        if (self._pending_rotation is not None
                and np.dot(self._pending_rotation[:, 0], new_axis)
                >= np.cos(np.radians(20.0))):
            self._pending_rotation_count += 1
        else:
            self._pending_rotation = pose.rotation.copy()
            self._pending_rotation_count = 1
        if self._pending_rotation_count < self.direction_confirmation_frames:
            return None
        self._pending_rotation = None
        self._pending_rotation_count = 0
        return pose

    def frame(self, color_message, depth_message, info, mask):
        color = color_message
        allowed = getattr(self.segmenter, 'input_sizes', None)
        if allowed is not None and (color.height, color.width) not in allowed:
            raise ValueError('ENGINE_IMAGE_SIZE_MISMATCH')
        if not fresh(self, color):
            raise ValueError('STALE_OR_OUT_OF_ORDER_RGB')
        if (not fresh(self, depth_message) or color.encoding not in ('rgb8', 'bgr8')
                or depth_message.encoding not in ('16UC1', '32FC1')
                or (depth_message.header.frame_id, depth_message.width, depth_message.height)
                != (color.header.frame_id, color.width, color.height)):
            raise ValueError('STALE_OR_UNALIGNED_DEPTH')
        self.k = intrinsics(info, color.header.frame_id, color.width, color.height)
        matrix = lookup(self.buffer, self.output_frame, color.header.frame_id, depth_message.header.stamp)
        rgb = pixels(color)
        raw_depth = pixels(depth_message)
        masks, scores = (external_masks(mask, color) if self.segmenter is None
                         else self.segmenter(rgb))
        board_mask = masks[self.board_class]
        xiaolan_mask = masks[self.xiaolan_class]
        has_board = bool(board_mask.any())
        has_body = bool(xiaolan_mask.any())
        score = float(scores[self.xiaolan_class])
        # Position needs credible body evidence, but does not require a complete silhouette.
        rejection = None
        if self.segmenter is not None and has_body:
            if not 0. <= score <= 1.:
                rejection = "INVALID_CONFIDENCE"
            elif score < self.xiaolan_complete_confidence:
                rejection = "LOW_CONFIDENCE"
        use_body = has_body and rejection is None
        use_board = has_board
        if self.segmenter is not None and (use_board or use_body):
            coverage = _tag_coverage(rgb, self._detect_tags)
            if coverage is not None:
                if use_board and _tag_dominated(board_mask, coverage):
                    use_board = False
                if use_body and _tag_dominated(xiaolan_mask, coverage):
                    rejection = "TAG_DOMINATED"
                    use_body = False
        if not use_body:
            self.reset_heading()

        bounds = _mask_bounds(xiaolan_mask) if use_body else None
        xiaolan_complete = use_body and _mask_is_complete(
            xiaolan_mask, score, self.xiaolan_complete_confidence,
            self.xiaolan_complete_minimum_pixels,
            self.xiaolan_complete_border_margin, bounds)
        body_center, body_scale = (_mask_center_scale(xiaolan_mask, bounds)
                                   if xiaolan_complete else (None, 0.))
        front_detections = (_feature_near_mask(_mask_detection(
            masks["front_feature"], scores["front_feature"]), xiaolan_mask, bounds=bounds)
            if xiaolan_complete and scores["front_feature"] >= self.front_feature_confidence else [])
        front_pixel = front_detections[0][0] if front_detections else None
        front_score = front_detections[0][1] if front_detections else 0.0
        green_detections = (_mask_detections(
            masks["top_green_feature"], scores["top_green_feature"])
            if xiaolan_complete and scores["top_green_feature"] >= self.green_feature_confidence else [])
        green_detections = _feature_near_mask(green_detections, xiaolan_mask, bounds=bounds)
        green_score = max((item[1] for item in green_detections), default=0.0)
        green_pair_valid = False
        if len(green_detections) >= 2 and body_scale > 0:
            separation = np.linalg.norm(
                green_detections[1][0] - green_detections[0][0])
            green_pair_valid = bool(
                separation >= self.green_pair_min_separation_ratio * body_scale)

        def estimate(depth, surface):
            pose = estimate_relative_pose(
                depth, surface, self.k, matrix, stride=self.depth_stride,
                maximum_rmse=self.maximum_rmse, minimum_normal_z=self.minimum_normal_z)
            if pose is not None:
                if not np.isfinite(pose.rotation).all():
                    raise ValueError('DEGENERATE_PLANE')
                return pose, pose.position
            return None, estimate_relative_position(
                depth, surface, self.k, matrix, stride=self.depth_stride)

        board = board_position = xiaolan = xiaolan_position = None
        if use_board or use_body:
            depth = raw_depth.astype(np.float32)
            if depth_message.encoding == '16UC1':
                depth[depth == 65535] = np.nan
                depth *= .001
            depth[(depth <= 0) | ~np.isfinite(depth)] = np.nan
            if use_board:
                board, board_position = estimate(depth, board_mask)
            if use_body:
                xiaolan, xiaolan_position = estimate(depth, xiaolan_mask)
        board_position_valid = board_position is not None
        xiaolan_position_valid = xiaolan_position is not None
        yaw_valid = False
        yaw_held = False
        front_orientation_valid = False
        green_orientation_valid = False
        direction_source = "none"
        if (self._last_front_stamp is not None and
                stamp_ns(color_message) - self._last_front_stamp > self.front_hold_seconds * 1e9):
            self.reset_heading()
        if xiaolan is not None and front_pixel is not None:
            oriented_xiaolan = orient_pose_from_pixels(
                xiaolan, body_center, front_pixel, self.k, matrix)
            oriented_xiaolan = self._accept_direction(oriented_xiaolan)
            if oriented_xiaolan is not None:
                xiaolan = oriented_xiaolan
                self._last_front_rotation = xiaolan.rotation.copy()
                self._last_front_stamp = stamp_ns(color_message)
                yaw_valid = True
                front_orientation_valid = True
                direction_source = "front_feature"
        if (xiaolan is not None and not yaw_valid and green_pair_valid
                and self._last_front_rotation is not None):
            # The two distinct top bumps provide a currently observed
            # unsigned front/back axis.  The front rectangle anchors its sign;
            # while hidden, select the current geometric long-axis sign that
            # remains continuous with that last anchored heading.
            oriented_xiaolan = _orient_pose_like_rotation(
                xiaolan, self._last_front_rotation)
            oriented_xiaolan = self._accept_direction(oriented_xiaolan)
            if oriented_xiaolan is not None:
                xiaolan = oriented_xiaolan
                self._last_front_rotation = xiaolan.rotation.copy()
                self._last_front_stamp = stamp_ns(color_message)
                yaw_valid = True
                green_orientation_valid = True
                direction_source = "green_track"
        if (xiaolan is not None and not yaw_valid
                and self._last_front_rotation is not None
                and self._last_front_stamp is not None):
            age = (stamp_ns(color_message) - self._last_front_stamp) * 1e-9
            if 0.0 <= age <= self.front_hold_seconds:
                # Keep the current XYZ estimate but reuse the last semantic
                # heading.  Never fall back to the rectangle long axis, whose
                # direction has an unavoidable 180-degree ambiguity.
                xiaolan = replace(xiaolan, rotation=self._last_front_rotation.copy())
                yaw_valid = True
                yaw_held = True
                direction_source = "held"
        if not fresh(self, color_message) or not fresh(self, depth_message):
            raise ValueError('STALE_RGBD_RESULT')
        inference_ms = self.segmenter.inference_ms if self._native else None
        if not has_board and not has_body:
            self.invalid('NO_SEGMENT', inference_ms)
            return
        if board is not None:
            self._publish_pose(self.board_pub, board, color_message.header.stamp)
        if board_position_valid:
            self._publish_position(
                self.board_position_pub, board_position, color_message.header.stamp)
        if xiaolan_position_valid:
            self._publish_position(
                self.xiaolan_position_pub, xiaolan_position,
                color_message.header.stamp)
        if xiaolan is not None and yaw_valid:
            self._publish_pose(self.xiaolan_pub, xiaolan, color_message.header.stamp)
        status = {
            "frame": self.output_frame, "source_stamp_ns": stamp_ns(color),
            "board_valid": board is not None,
            "board_position_valid": board_position_valid,
            "xiaolan_valid": xiaolan_position_valid and yaw_valid,
            "xiaolan_position_valid": xiaolan_position_valid,
            "xiaolan_complete": xiaolan_complete,
            "xiaolan_yaw_valid": yaw_valid,
            "xiaolan_yaw_held": yaw_held,
            "xiaolan_direction_source": direction_source,
            "board_score": scores[self.board_class],
            "xiaolan_score": score if np.isfinite(score) else None,
            "xiaolan_front_valid": front_orientation_valid,
            # Retain legacy names so existing monitors keep working.  The
            # count now means front-feature instances rather than pose points.
            "xiaolan_front_keypoint_count": 1 if front_pixel is not None else 0,
            "xiaolan_front_score": front_score,
            "xiaolan_front_feature_count": len(front_detections),
            "xiaolan_green_feature_count": len(green_detections),
            "xiaolan_green_pair_valid": green_pair_valid,
            "xiaolan_green_orientation_valid": green_orientation_valid,
            "xiaolan_green_score": green_score,
            "board_plane_rmse": None if board is None else board.plane_rmse,
            "xiaolan_plane_rmse": None if xiaolan is None else xiaolan.plane_rmse,
        }
        if inference_ms is not None:
            status['inference_ms'] = inference_ms
        if has_board and not use_board:
            status["board_position_reason"] = "TAG_DOMINATED"
        if rejection:
            status["xiaolan_position_reason"] = rejection
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
