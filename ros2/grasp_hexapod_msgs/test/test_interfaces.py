"""Check the original declarations and round-trip the generated ROS 2 types."""

from pathlib import Path

from rclpy.serialization import deserialize_message, serialize_message

from grasp_hexapod_msgs import msg, srv


# Ordered declarations frozen independently from a07d2a6, including service separators.
CONTRACT = {
    "BtNodeState.msg": [
        'string name', 'string status', 'string feedback',
        'uint32 depth', 'bool   is_leaf',
    ],
    "BtStateArray.msg": [
        'std_msgs/Header header', 'string tree_name', 'string root_status',
        'string mission_status', 'string active_phase', 'string active_feedback',
        'BtNodeState[] nodes',
    ],
    "EncoderState.msg": [
        'std_msgs/Header header', 'bool landed', 'float64 angle',
        'string reason',
    ],
    "ModeStatus.msg": [
        'std_msgs/Header header', 'string mode', 'string status',
        'uint64 run', 'string message',
    ],
    "RemoteCmd.msg": [
        'string mode', 'float32 vx', 'float32 vy',
        'float32 vyaw', 'bool reset_edge', 'bool enable_edge',
        'bool climb_edge', 'bool dock_edge',
    ],
    "SensorHealth.msg": [
        'string name', 'bool online', 'bool fresh',
        'float32 freq_hz', 'float32 age_s', 'string reason',
    ],
    "SensorHealthArray.msg": [
        'std_msgs/Header header', 'SensorHealth[] sensors',
    ],
    "GripperAct.srv": [
        'string action', '---', 'bool success',
        'string message',
    ],
    "SimInject.srv": [
        'string action', '---', 'bool success',
        'string message',
    ],
    "SwitchMode.srv": [
        'string target_mode', '---', 'bool success',
        'string message',
    ],
}


def fields(path):
    lines = [line.partition('#')[0].strip() for line in path.read_text().splitlines()]
    return [line.replace('Header header', 'std_msgs/Header header')
            if line.startswith('Header ') else line for line in lines if line]


def round_trip(instance):
    assert deserialize_message(serialize_message(instance), type(instance)) == instance


def test_interfaces():
    package = Path(__file__).resolve().parents[1]
    for kind, count in [('msg', 7), ('srv', 3)]:
        paths = sorted((package / kind).glob('*.' + kind))
        assert len(paths) == count
        for path in paths:
            assert fields(path) == CONTRACT[path.name]
            if kind == 'msg':
                round_trip(getattr(msg, path.stem)())
            else:
                service = getattr(srv, path.stem)
                round_trip(service.Request())
                round_trip(service.Response(success=True, message='离线预览'))

    round_trip(msg.SensorHealthArray(sensors=[msg.SensorHealth(name='imu', fresh=True)]))
    round_trip(msg.BtStateArray(nodes=[msg.BtNodeState(name='站立', depth=1)]))
