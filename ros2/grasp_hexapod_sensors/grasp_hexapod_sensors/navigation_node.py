"""Publish a pv_map snapshot only after a fresh pair of fixes and a fresh IMU frame."""

import math
import time

import numpy as np
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, Quaternion, Point
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from rclpy.qos import qos_profile_sensor_data

from .common import (BASE, BOARD, BOUNDARY, CONFIG, FIX, IMU, XIAOLAN, SensorNode,
                     fix_valid, imu_valid, load_config, positive, run, simulated, stamp_ns, xyzw)
from .navigation import NavigationCalibration, RelativePoseEstimator, quaternion_from_rotation


class NavigationNode(SensorNode):
    def __init__(self, **kwargs):
        super().__init__("navigation_node", **kwargs)
        sim = self.declare_parameter("simulation", False).value
        default = CONFIG / ("navigation_sim.yaml" if sim else "navigation_rtk_imu.yaml")
        config = load_config(self.declare_parameter("config", "").value or default)
        if config.get("simulation_only", False) is not sim:
            raise ValueError("simulation_only calibration and simulation parameter disagree")
        self.calibration = NavigationCalibration.from_mapping(config)
        self.estimator = RelativePoseEstimator(self.calibration)
        if simulated(self.get_namespace()) != sim:
            raise ValueError("simulation requires an isolated /hexapod_sim namespace")
        self.check_topics((FIX, XIAOLAN, IMU, BASE, BOARD, BOUNDARY))
        if config.get("panel_frame") != "pv_map":
            raise ValueError("expected pv_map calibration")
        for gate in ("require_known_covariance", "require_known_imu_orientation_covariance",
                     "require_gbas_fix"):
            if config.get(gate, True) is not True:
                raise ValueError("required navigation check disabled: " + gate)
        for key in ("max_fix_age_s", "max_imu_age_s", "max_fix_skew_s", "max_sensor_skew_s",
                    "max_horizontal_std_m", "max_imu_orientation_std_deg", "publish_rate_hz"):
            positive(config[key], key)
        self.config = config
        self.last = {FIX: 0, XIAOLAN: 0, IMU: 0}
        self.pending = {}
        self.base = self.create_publisher(PoseStamped, BASE, 1)
        self.board = self.create_publisher(PoseStamped, BOARD, 1)
        self.boundary = self.create_publisher(PolygonStamped, BOUNDARY, 1)
        for topic, msg_type in ((FIX, NavSatFix), (XIAOLAN, NavSatFix), (IMU, Imu)):
            self.create_subscription(msg_type, topic, lambda msg, t=topic: self.receive(t, msg),
                                     qos_profile_sensor_data)
        self.create_timer(1. / config["publish_rate_hz"], self.publish_snapshot, clock=self.steady)

    def receive(self, topic, msg):
        self.pending.pop(topic, None)
        stamp = stamp_ns(msg)
        if stamp <= self.last[topic] or stamp > self.get_clock().now().nanoseconds:
            return
        self.last[topic] = stamp
        if topic == IMU:
            limit = math.radians(self.config["max_imu_orientation_std_deg"])
            if not imu_valid(msg) or max(msg.orientation_covariance[::4]) > limit ** 2:
                return
        else:
            if (not fix_valid(msg) or msg.status.status != NavSatStatus.STATUS_GBAS_FIX
                    or max(msg.position_covariance[0], msg.position_covariance[4])
                    > self.config["max_horizontal_std_m"] ** 2):
                return
        self.pending[topic] = (msg, time.monotonic())

    def publish_snapshot(self):
        if len(self.pending) < 3:
            return
        latest, earliest = max(self.last.values()), min(self.last.values())
        if (abs(self.last[FIX] - self.last[XIAOLAN]) > self.config["max_fix_skew_s"] * 1e9
                or latest - earliest > self.config["max_sensor_skew_s"] * 1e9):
            return
        now = self.get_clock().now().nanoseconds
        for topic, (_, received) in self.pending.items():
            limit = self.config["max_imu_age_s" if topic == IMU else "max_fix_age_s"]
            if not (0 <= now - self.last[topic] <= limit * 1e9 and time.monotonic() - received <= limit):
                return

        def coordinates(topic):
            fix = self.pending[topic][0]
            return fix.latitude, fix.longitude, fix.altitude

        poses = self.estimator.estimate(coordinates(FIX), coordinates(XIAOLAN),
                                        xyzw(self.pending[IMU][0].orientation))
        stamp = self.pending[min(self.last, key=self.last.get)][0].header.stamp
        self.pending.clear()
        if not np.isfinite(poses).all():
            return
        for transform, pub in zip(poses, (self.base, self.board)):
            msg = PoseStamped()
            msg.header.frame_id, msg.header.stamp = "pv_map", stamp
            x, y, z = map(float, transform[:3, 3])
            msg.pose.position = Point(x=x, y=y, z=z)
            x, y, z, w = map(float, quaternion_from_rotation(transform[:3, :3]))
            msg.pose.orientation = Quaternion(x=x, y=y, z=z, w=w)
            pub.publish(msg)
        region = PolygonStamped()
        region.header.frame_id, region.header.stamp = "pv_map", stamp
        region.polygon.points = [Point32(x=float(x), y=float(y))
                                 for x, y in self.calibration.pv_boundary_xy_m]
        self.boundary.publish(region)


def main():
    run(NavigationNode)
