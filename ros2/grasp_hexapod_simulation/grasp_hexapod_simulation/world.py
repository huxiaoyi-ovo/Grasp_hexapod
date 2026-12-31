"""Build a private Harmonic world from the installed robot, never edit the export."""
from pathlib import Path
import struct
import subprocess
import xml.etree.ElementTree as ET

from .model import DESCRIPTION, NAMES, STAND, URDF

FEEDBACK = "/model/grasp_hexapod/feedback"
COMMAND = "/model/grasp_hexapod/target/"


def standing_robot():
    import numpy as np
    from scipy.spatial.transform import Rotation

    def vector(text):
        return np.array([float(x) for x in text.split()])

    def transform(origin):
        result = np.eye(4)
        if origin is not None:
            angles = vector(origin.get("rpy", "0 0 0"))
            result[:3, :3] = Rotation.from_euler("xyz", angles).as_matrix()
            result[:3, 3] = vector(origin.get("xyz", "0 0 0"))
        return result

    robot = ET.parse(URDF)
    poses = {"base_link": np.eye(4)}
    for joint in robot.findall("joint"):
        q = STAND[joint.attrib["name"]]
        origin = joint.find("origin")
        pose = transform(origin)
        # GZ starts at zero. Move the joint frame to Q_STAND and translate both stops.
        axis = vector(joint.find("axis").attrib["xyz"])
        pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(q * axis).as_matrix()
        rpy = Rotation.from_matrix(pose[:3, :3]).as_euler("xyz")
        origin.set("rpy", " ".join(map(str, rpy)))
        poses[joint.find("child").attrib["link"]] = poses[joint.find("parent").attrib["link"]] @ pose
        limit = joint.find("limit")
        for key in ("lower", "upper"):
            limit.set(key, str(float(limit.attrib[key]) - q))

    # Resolve all meshes locally. Use the actual binary STL vertices in each
    # collision frame to place the lowest point 0.5 mm above the ground.
    for mesh in robot.iter("mesh"):
        uri = mesh.attrib["filename"]
        prefix = "package://grasp_hexapod_description/meshes/"
        if not uri.startswith(prefix) or Path(uri).name != uri[len(prefix):]:
            raise ValueError(f"expected an installed mesh: {uri}")
        mesh.set("filename", (DESCRIPTION / "meshes" / Path(uri).name).resolve(strict=True).as_uri())

    lowest = []
    triangle = np.dtype([("normal", "<3f"), ("corners", "<9f"), ("attr", "<u2")])
    for link in robot.findall("link"):
        for collision in link.findall("collision"):
            mesh = collision.find("geometry/mesh")
            path = DESCRIPTION / "meshes" / Path(mesh.attrib["filename"]).name
            data = path.read_bytes()
            count, = struct.unpack_from("<I", data, 80)
            if not count or len(data) != 84 + count * triangle.itemsize:
                raise ValueError(f"invalid binary STL: {path}")
            faces = np.frombuffer(data, dtype=triangle, offset=84)
            vertices = faces["corners"].reshape(-1, 3) * vector(mesh.get("scale", "1 1 1"))
            pose = poses[link.attrib["name"]] @ transform(collision.find("origin"))
            lowest.append(float((vertices @ pose[2, :3]).min() + pose[2, 3]))
    return robot, 0.0005 - min(lowest)


def make_world(folder):
    robot, height = standing_robot()
    urdf = folder / "stand.urdf"
    robot.write(urdf, encoding="utf-8", xml_declaration=True)
    sdf = ET.fromstring(subprocess.check_output(["gz", "sdf", "-p", str(urdf)], timeout=20))
    model = sdf.find("model")
    sdf.remove(model)
    ET.SubElement(model, "pose").text = f"0 0 {height:.12g} 0 0 0"
    world = ET.fromstring("""
    <world name="hexapod">
      <physics name="hexapod" type="ignored">
        <max_step_size>0.0005</max_step_size>
        <real_time_factor>1.0</real_time_factor>
      </physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <model name="ground">
        <static>true</static>
        <link name="floor">
          <collision name="ground">
            <geometry><plane><normal>0 0 1</normal><size>5 5</size></plane></geometry>
          </collision>
        </link>
      </model>
    </world>""")
    world.append(model)
    sdf.append(world)
    joints = {j.attrib["name"]: j for j in model.findall("joint[@type='revolute']")}
    if set(joints) != set(NAMES):
        raise ValueError("Gazebo conversion changed the joint list")
    for name in NAMES:
        effort = float(joints[name].findtext("axis/limit/effort"))
        ctrl = ET.SubElement(model, "plugin", filename="gz-sim-joint-position-controller-system",
                             name="gz::sim::systems::JointPositionController")
        for key, value in dict(joint_name=name, topic=COMMAND + name, initial_position=0.0,
                               p_gain=100.0, i_gain=0.0, d_gain=0.8,
                               cmd_min=-effort, cmd_max=effort).items():
            ET.SubElement(ctrl, key).text = str(value)
    state = ET.SubElement(model, "plugin", filename="gz-sim-joint-state-publisher-system",
                          name="gz::sim::systems::JointStatePublisher")
    ET.SubElement(state, "update_rate").text = "60"
    ET.SubElement(state, "topic").text = FEEDBACK
    for name in NAMES:
        ET.SubElement(state, "joint_name").text = name
    path = folder / "world.sdf"
    ET.ElementTree(sdf).write(path, encoding="utf-8", xml_declaration=True)
    return path
