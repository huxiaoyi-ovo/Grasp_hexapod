"""Synthetic interface inputs. The pose follows the plan, with no dynamics model."""

import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from geometry_msgs.msg import PoseStamped
from grasp_hexapod_msgs.msg import EncoderState, ModeStatus
from grasp_hexapod_msgs.srv import SimInject
import numpy as np
from grasp_hexapod_runtime.runner import run_node
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix
from std_msgs.msg import Bool, String
from xiaolan_yolo_detection.msg import XiaolanDetection

from .common import MODE, check_endpoints

INJECT = "grasp_hexapod/sim_inject"
STATE = "grasp_hexapod/sim_state"
REFERENCE = "grasp_hexapod/sim/climb_reference"
LOCK = "grasp_hexapod/dock/lock_confirmed"
XIAOLAN = "grasp_hexapod/xiaolan/rtk/fix"
IMU = "grasp_hexapod/imu"
ENCODER = "grasp_hexapod/encoder_state"
LANDING = "grasp_hexapod/landing_confirmed"
ACTIONS = {
    "landed": ("landed", True), "not_landed": ("landed", False),
    "encoder_off": ("encoder", False), "encoder_on": ("encoder", True),
    "rtk_bad": ("rtk_ok", False), "rtk_ok": ("rtk_ok", True),
    "front_off": ("front", False), "front_on": ("front", True),
    "dock_off": ("dock", False), "dock_on": ("dock", True),
}


class Images:
    """The front colour frame contains tag 255. BBox is explicitly synthetic."""

    def __init__(self, node):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        draw = (cv2.aruco.generateImageMarker if hasattr(cv2.aruco, "generateImageMarker")
                else cv2.aruco.drawMarker)
        tag = draw(dictionary, 255, 101)
        matrix = cv2.getPerspectiveTransform(
            np.float32([[0, 0], [100, 0], [100, 100], [0, 100]]),
            np.float32([[336, 190], [436, 190], [436, 290], [336, 289]]))
        gray = cv2.warpPerspective(tag[::-1, ::-1], matrix, (640, 480),
                                   flags=cv2.INTER_NEAREST, borderValue=255)
        pixels = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
        color = Image(width=640, height=480, encoding="rgb8", step=1920, data=pixels.tobytes())
        depth = Image(width=640, height=480, encoding="16UC1", step=1280,
                      data=np.full((480, 640), 440, "<u2").tobytes())
        info = CameraInfo(width=640, height=480, k=[300., 0., 320., 0., 300., 240., 0., 0., 1.])
        box = XiaolanDetection(image_width=640, image_height=480, detected=True,
                               bbox_x=240, bbox_y=130, bbox_width=161, bbox_height=221,
                               center_u=320, center_v=240, confidence=.99, reason="SYNTHETIC_BBOX")
        control = Path(get_package_share_directory("grasp_hexapod_control"))
        ring = cv2.imread(str(control / "fixtures/full.png"), cv2.IMREAD_GRAYSCALE)
        if ring is None:
            raise ValueError("installed ring fixture missing")
        h, w = ring.shape
        mono = Image(width=w, height=h, step=w, encoding="mono8", data=ring.tobytes())
        bottom = CameraInfo(width=w, height=h,
                            k=[200., 0., 679.910188, 0., 200., 349.913702+.065/.182*360.625123,
                               0., 0., 1.])
        front = {"camera/color/camera_info": info, "camera/depth/camera_info": info,
                 "camera/color/image_raw": color, "camera/depth/image_raw": depth,
                 "xiaolan/detection": box}
        dock = {"dock_camera/camera_info": bottom, "dock_camera/image_raw": mono}
        check_endpoints(node, [*front, *dock])

        def outputs(stream, frame):
            result = []
            for topic, msg in stream.items():
                msg.header.frame_id = frame
                result.append((node.create_publisher(type(msg), topic, 2), msg))
            return result

        self.front = outputs(front, "camera_color_optical_frame")
        self.dock = outputs(dock, "dock_optical_frame")

    def publish(self, stamp, front, dock):
        for enabled, stream in ((front, self.front), (dock, self.dock)):
            if enabled:
                for pub, msg in stream:
                    msg.header.stamp = stamp
                    pub.publish(msg)


def fixes(stamp, point, precise):
    board = NavSatFix(latitude=30., longitude=118., altitude=10., position_covariance_type=2)
    board.header.frame_id = "rtk"
    board.header.stamp = stamp
    board.status.status = 2
    board.position_covariance = [.0001, 0., 0., 0., .0001, 0., 0., 0., .0001]
    base = NavSatFix(latitude=30. + (point.y - .037694497636) / 110852.62,
                     longitude=118. + (point.x - .55) / 96486.28,
                     altitude=10. + point.z + .0698846805, position_covariance_type=2)
    base.header, base.status = board.header, board.status
    base.position_covariance = [.0001, 0., 0., 0., .0001, 0., 0., 0., .0001 if precise else .09]
    return board, base


class SimInputs(Node):
    def __init__(self, **kwargs):
        kwargs.setdefault("namespace", "/hexapod_sim")
        super().__init__("sim_inputs", **kwargs)
        check_endpoints(self, (STATE, MODE, REFERENCE, LOCK, XIAOLAN, "fix", IMU,
                               ENCODER, LANDING), (INJECT,))
        self.images = Images(self)
        self.flags = dict(landed=False, encoder=True, rtk_ok=True, front=True, dock=True)
        self.reference = PoseStamped()
        self.reference.pose.orientation.w = 1.
        self.mode = ModeStatus()
        self.received = self.locked_run = 0
        self.create_subscription(PoseStamped, REFERENCE, self.mirror, 1)
        self.create_subscription(ModeStatus, MODE, self.update_mode, 5)
        self.board = self.create_publisher(NavSatFix, XIAOLAN, 2)
        self.base = self.create_publisher(NavSatFix, "fix", 2)
        self.imu = self.create_publisher(Imu, IMU, 2)
        self.encoder = self.create_publisher(EncoderState, ENCODER, 2)
        self.landing = self.create_publisher(Bool, LANDING, 2)
        self.lock = self.create_publisher(Bool, LOCK, 2)
        self.state = self.create_publisher(String, STATE, 2)
        self.create_service(SimInject, INJECT, self.inject)
        self.create_timer(.095, self.video)
        self.create_timer(1. / 80., self.attitude)
        self.create_timer(.05, self.stream)
        self.create_timer(.2, self.report)

    def mirror(self, msg):
        self.reference = msg

    def update_mode(self, msg):
        self.mode = msg
        self.received = time.monotonic()

    def can_lock(self):
        msg = self.mode
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        return (msg.mode == "dock" and msg.status == "running" and msg.message == "dock:aligned"
                and self.flags["dock"] and msg.run > self.locked_run
                and time.monotonic() - self.received < 1.25 and stamp > 0
                and 0 <= self.get_clock().now().nanoseconds - stamp < 1250000000)

    def inject(self, req, response):
        action = req.action
        if action == "lock" and self.can_lock() and self.lock.get_subscription_count():
            self.locked_run = self.mode.run
            self.lock.publish(Bool(data=True))
        elif action in ACTIONS:
            key, value = ACTIONS[action]
            self.flags[key] = value
        else:
            response.message = ("wait for a new dock:aligned" if action == "lock"
                                else "unknown simulation action")
            return response
        response.success, response.message = True, action
        self.report()
        return response

    def report(self):
        msg = self.mode
        state = dict(self.flags, can_lock=self.can_lock(), mode=msg.mode, status=msg.status,
                     run=msg.run, message=msg.message)
        self.state.publish(String(data=json.dumps(state, ensure_ascii=False)))

    def video(self):
        self.images.publish(self.get_clock().now().to_msg(), self.flags["front"], self.flags["dock"])

    def attitude(self):
        msg = Imu(orientation=self.reference.pose.orientation)
        msg.header.frame_id = "imu"
        msg.header.stamp = self.get_clock().now().to_msg()
        variance = math.radians(.6) ** 2
        msg.orientation_covariance = [variance, 0., 0., 0., variance, 0., 0., 0., variance]
        msg.linear_acceleration.z = 9.80665
        self.imu.publish(msg)

    def stream(self):
        stamp = self.get_clock().now().to_msg()
        board, base = fixes(stamp, self.reference.pose.position, self.flags["rtk_ok"])
        self.board.publish(board)
        self.base.publish(base)
        if self.flags["encoder"]:
            landed = self.flags["landed"]
            msg = EncoderState(landed=landed, angle=90063 * 360. / 262144 if landed else 0.,
                               reason="simulation")
            msg.header.stamp = stamp
            self.encoder.publish(msg)
            self.landing.publish(Bool(data=landed))


def main():
    run_node(SimInputs)
