"""Simulation isolation shared by launches, input generators and acceptance."""

import os
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory

PKG = "grasp_hexapod_bringup"
SHARE = Path(get_package_share_directory(PKG))
MODE = "grasp_hexapod/mode_status"
SWITCH = "grasp_hexapod/switch_mode"
HOLD = "grasp_hexapod/hold_motion"
LEGS = ("lb", "lf", "lm", "rb", "rf", "rm")


def namespace(value):
    if not re.fullmatch(r"/?hexapod_sim(?:/[a-zA-Z_][a-zA-Z0-9_]*)*", value):
        raise ValueError("use hexapod_sim or a child namespace")
    return "/" + value.lstrip("/")


def check_endpoints(node, topics, services=()):
    # Do not allow rewiring a simulated measurement into another role, even
    # within the same namespace (e.g. a pose reference into navigation).
    prefix = namespace(node.get_namespace()) + "/"
    for resolve, names in ((node.resolve_topic_name, topics), (node.resolve_service_name, services)):
        for name in names:
            if resolve(name) != prefix + name:
                raise ValueError("remapping simulated endpoint is forbidden: " + name)


def local_environment(local_shm=True):
    """Pass the returned variables only to the participating local processes."""
    env = {"ROS_LOCALHOST_ONLY": "1"} if os.getenv("ROS_DISTRO") == "humble" else {
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
    if local_shm:
        profile = str(SHARE / "config/sim_only_fastdds.xml")
        env.update(RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                   FASTRTPS_DEFAULT_PROFILES_FILE=profile,
                   FASTDDS_DEFAULT_PROFILES_FILE=profile)
    return env
