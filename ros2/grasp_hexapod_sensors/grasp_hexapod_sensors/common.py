"""Sensor endpoint isolation and shared measurement checks."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
from grasp_hexapod_runtime.runner import run_node as run
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
import yaml

IMU = "grasp_hexapod/imu"
FIX = "fix"
XIAOLAN = "grasp_hexapod/xiaolan/rtk/fix"
NAV = "grasp_hexapod/navigation/"
BASE = NAV + "base_pose"
BOARD = NAV + "xiaolan_pose"
BOUNDARY = NAV + "pv_boundary"
CONFIG = Path(get_package_share_directory("grasp_hexapod_sensors")) / "config"


def load_config(path):
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, dict):
        raise ValueError("expected a YAML mapping")
    return data


def positive(value, name):
    if not math.isfinite(value) or value <= 0.:
        raise ValueError(name + " must be finite and positive")
    return value


def simulated(name):
    return name == "/hexapod_sim" or name.startswith("/hexapod_sim/")


class SensorNode(Node):
    def __init__(self, name, **kwargs):
        kwargs.setdefault("namespace", "/hexapod_sim")
        super().__init__(name, **kwargs)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)

    def check_topics(self, names):
        prefix = self.get_namespace().rstrip("/") + "/"
        resolved = [self.resolve_topic_name(n) for n in names]
        if len(set(resolved)) != len(resolved):
            raise ValueError("aliased sensor topics")
        for name in resolved:
            if not name.startswith(prefix) or simulated(name) != simulated(self.get_namespace()):
                raise ValueError("sensor endpoint outside current namespace: " + name)


def stamp_ns(msg):
    stamp = msg.header.stamp
    if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000:
        return 0
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def xyz(point):
    return (point.x, point.y, point.z)


def xyzw(q):
    return (*xyz(q), q.w)


def unit_quaternion(q):
    return abs(math.hypot(*xyzw(q)) - 1.) <= .01


def covariance_ok(values):
    cov = np.asarray(values).reshape(3, 3)
    # For an exact diagonal matrix, its diagonal entries are the eigenvalues.
    if (cov.dtype == np.float64
            and cov[0, 1] == 0. and cov[0, 2] == 0.
            and cov[1, 0] == 0. and cov[1, 2] == 0.
            and cov[2, 0] == 0. and cov[2, 1] == 0.):
        x, y, z = cov[0, 0], cov[1, 1], cov[2, 2]
        return np.bool_(math.isfinite(x) and x > 0. and math.isfinite(y) and y > 0.
                        and math.isfinite(z) and z > 0.)
    return (np.isfinite(cov).all() and (cov.diagonal() > 0.).all()
            and np.allclose(cov, cov.T, atol=1e-12, rtol=0.)
            and np.linalg.eigvalsh(cov).min() >= 0.)


def fix_valid(fix):
    return (fix.status.status in (0, 1, 2) and -90. <= fix.latitude <= 90.
            and -180. <= fix.longitude <= 180. and math.isfinite(fix.altitude)
            and fix.position_covariance_type in (1, 2, 3)
            and covariance_ok(fix.position_covariance))


def imu_valid(imu):
    return (unit_quaternion(imu.orientation)
            and all(math.isfinite(v) for v in (*xyz(imu.angular_velocity), *xyz(imu.linear_acceleration)))
            and covariance_ok(imu.orientation_covariance))
