"""Shared ROS-facing angles always use the original URDF joint coordinates."""
import json
import math
import os
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

PKG = "grasp_hexapod_simulation"
SHARE = Path(get_package_share_directory(PKG))
DESCRIPTION = Path(get_package_share_directory("grasp_hexapod_description"))
URDF = DESCRIPTION / "urdf/grasp_hexapod.urdf"
STAND = json.loads((SHARE / "stand.json").read_text())
NAMES = tuple(STAND)
LIMITS = {j.attrib["name"]: tuple(float(j.find("limit").attrib[k]) for k in ("lower", "upper"))
          for j in ET.parse(URDF).getroot().findall("joint") if j.get("type") == "revolute"}
if len(NAMES) != 18 or set(STAND) != set(LIMITS):
    raise RuntimeError("installed robot and controller joint names disagree")


def namespace(value):
    if not re.fullmatch(r"/?hexapod_sim(?:/[a-zA-Z_][a-zA-Z_0-9]*)+", value):
        raise ValueError("use a dedicated namespace under /hexapod_sim/")
    return "/" + value.lstrip("/")


def guard(node, topics):
    parent = namespace(node.get_namespace()) + "/"
    for topic in topics:
        if node.resolve_topic_name(topic) != parent + topic:
            raise ValueError("simulation topic remap rejected: " + topic)


def in_limits(values):
    return (len(values) == len(NAMES)
            and all(LIMITS[key][0] <= x <= LIMITS[key][1] for key, x in zip(NAMES, values)))


def ordered(msg):
    if len(msg.name) != len(NAMES) or set(msg.name) != set(NAMES):
        raise ValueError("expected all 18 distinct URDF joints")
    order = [msg.name.index(key) for key in NAMES]
    result = []
    for data in (msg.position, msg.velocity, msg.effort):
        if len(data) not in (0, len(NAMES)) or not all(map(math.isfinite, data)):
            raise ValueError("malformed joint array")
        result.append([data[i] for i in order] if len(data) else [])
    if not result[0]:
        raise ValueError("joint positions are required")
    return result


def offsets(msg, now_ns, previous_ns):
    ts = msg.header.stamp
    stamp = ts.sec * 10**9 + ts.nanosec
    if ts.nanosec >= 10**9 or stamp <= previous_ns or not 0 <= now_ns - stamp <= 200000000:
        raise ValueError("zero, stale, future or replayed stamp")
    position, velocity, effort = ordered(msg)
    if velocity or effort or not in_limits(position):
        raise ValueError("commands must contain only positions within original URDF limits")
    return stamp, [x - STAND[key] for key, x in zip(NAMES, position)]


def original(msg):
    position, velocity, effort = ordered(msg)
    return [x + STAND[key] for key, x in zip(NAMES, position)], velocity, effort


def local_only(environment=None):
    # The launch description passes a child copy. Direct invocations use this process.
    env = os.environ if environment is None else environment
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY",
                "ROS_AUTOMATIC_DISCOVERY_RANGE"):
        env.pop(key, None)
    if env.get("ROS_DISTRO") == "humble":
        env["ROS_LOCALHOST_ONLY"] = "1"
    else:
        env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
