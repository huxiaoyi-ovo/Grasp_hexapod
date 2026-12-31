"""A launch group has one owner of switch_mode and always uses mock boards."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .common import PKG, local_environment, namespace

BACKENDS = ("cpu", "cuda", "tensorrt", "tensorrt_native")
CHAIN = ("demo", "full_chain")
SEQUENCE = ("demo", "full_mission", "phase1_visual", "phase1_visual_bench")


def options(entry):
    flags = dict(local_shm=True)
    if entry in CHAIN:
        flags.update(enable_tasks=False, remote_test=False)
    if entry in SEQUENCE:
        flags.update(start_sequence=False)
    if entry in ("demo", "full_mission"):
        flags.update(home_before_dock=False)
    if entry == "full_mission":
        flags.update(use_sim_fixture=False)
    if entry != "demo":
        flags.update(start_rtk_imu_navigation=False)
        if entry == "phase1_visual_bench":
            flags.update(start_depth=False)
        else:
            flags.update(start_perception=False)
    return flags


def setup(context, entry):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    ns = namespace(value("namespace"))
    flags = {name: value(name) == "true" for name in options(entry)}
    sim = entry == "demo" or flags.get("use_sim_fixture", False)
    if "start_perception" in flags:
        backend = value("detector_backend")
        cache = value("engine_cache_dir")
        if backend not in BACKENDS:
            raise ValueError("detector_backend must be cpu, cuda, tensorrt or tensorrt_native")
        if (backend != "cpu" or cache) and (sim or not flags["start_perception"]):
            raise ValueError("detector_backend and engine_cache_dir require start_perception:=true "
                             "without a simulated fixture")
        if backend in ("tensorrt", "tensorrt_native") and not Path(cache).is_absolute():
            raise ValueError(f"{backend} requires an explicit absolute engine_cache_dir")
    sequence = flags.get("start_sequence", False)
    phase1 = entry.startswith("phase1_")
    stop = value("stop_after") if entry in ("demo", "full_mission") else ""
    if sequence and (flags.get("enable_tasks") or flags.get("remote_test")):
        raise ValueError("start_sequence cannot be combined with enable_tasks or remote_test")
    if sequence and not phase1 and not sim and stop not in ("home", "spin_search", "approach"):
        raise ValueError("climb/dock require the simulated fixture. Example: ros2 launch "
                         "grasp_hexapod_bringup full_mission.launch.py start_sequence:=true "
                         "use_sim_fixture:=true")
    env = local_environment(flags["local_shm"])
    actions = []

    def add(pkg, executable, name=None, **params):
        actions.append(Node(package=pkg, executable=executable, name=name,
                            namespace=ns, output="screen", additional_env=env,
                            remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
                            parameters=[params] if params else []))

    for side in ("left", "right"):
        add("grasp_hexapod_servo", "servo_node", "servo_" + side + "_node",
            side=side, backend="mock", enable_hardware=False)
    add("grasp_hexapod_bt_control", "bt_control_node", enable_sim_climb=sim,
        enable_sim_dock=sim, require_climb_monitor=sim, dock_image_is_rectified=sim,
        visual_guidance_enabled=True, tag_guidance_enabled=True)
    if sim:
        add(PKG, "sim_inputs")
    if sim or flags.get("start_perception") or flags.get("start_depth"):
        vision = "xiaolan_yolo_detection"
        if not sim and flags.get("start_perception"):
            add(vision, "xiaolan_yolo_node", backend=backend,
                engine_cache_dir=ParameterValue(cache, value_type=str))
        add(vision, "xiaolan_target_3d_node")
        add(vision, "xiaolan_tag_node", tag_id=255, tag_size_m=.05)
    if sim or flags.get("start_rtk_imu_navigation"):
        add("grasp_hexapod_sensors", "navigation_node", simulation=True)
    if entry in CHAIN or sim:
        add("grasp_hexapod_sensors", "sensor_health_monitor_native")
    if sequence:
        add(PKG, "sequence", start_sequence=True, phase1=phase1,
            home_before_dock=flags.get("home_before_dock", False), stop_after=stop)
    elif entry in CHAIN:
        if flags["remote_test"]:
            add("grasp_hexapod_bt", "remote_control")
        add("grasp_hexapod_bt", "run_real_bt", enable_tasks=flags["enable_tasks"],
            remote_test=flags["remote_test"])
    return actions


def description(entry):
    args = [DeclareLaunchArgument("namespace", default_value="hexapod_sim")]
    for key, default in options(entry).items():
        args.append(DeclareLaunchArgument(key, choices=["false", "true"],
                                          default_value=str(default).lower()))
    if "start_perception" in options(entry):
        args.append(DeclareLaunchArgument("detector_backend", default_value="cpu", choices=BACKENDS))
        args.append(DeclareLaunchArgument("engine_cache_dir", default_value=""))
    if entry in ("demo", "full_mission"):
        args.append(DeclareLaunchArgument("stop_after", default_value="", choices=[
            "", "home", "spin_search", "approach", "climb", "dock"]))
    return LaunchDescription([*args, OpaqueFunction(function=setup, args=[entry])])
