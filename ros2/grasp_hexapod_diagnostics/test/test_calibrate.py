import json
import math
from pathlib import Path
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from grasp_hexapod_bringup.common import local_environment
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data

from grasp_hexapod_diagnostics import calibrate as cal


@pytest.mark.parametrize('args', [
    [], ['--namespace', '/'], ['--namespace', '/bad//name'], ['--namespace', '/bad:='],
    ['--namespace', 'test', '--duration', 'nan'], ['--namespace', 'test', '--duration', '0'],
    ['--namespace', 'test', '--tag-id', '587'], ['--namespace', 'test', '--port', 'invalid'],
    ['--namespace', 'test', '--ros-args', '-r', 'lb_pos:=escape'],
    ['--namespace', 'test', '--discovery-timeout', 'nan'],
    ['--namespace', 'test', '--discovery-timeout', '-1'],
    ['--namespace', 'test', '--discovery-timeout', '30.01'],
])
def test_reject_arguments(args):
    with pytest.raises(SystemExit) as exc:
        cal.parse_args(args)
    assert exc.value.code != 0


def message(topic, stamp, stand, yaw_deg=0.):
    msg = cal.TOPICS[topic]()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, cal.NS)
    angle = math.radians(yaw_deg) / 2
    if topic in cal.LEGS:
        msg.name = sorted(cal.LEGS[topic], reverse=True)
        msg.position = [stand[name] for name in msg.name]
        if topic == 'rm_pos':
            msg.position[1] += .04
        return msg
    if topic == cal.IMU:
        msg.header.frame_id = 'imu_link'
        msg.orientation.w, msg.orientation.z = math.cos(angle), math.sin(angle)
        msg.orientation_covariance = [.01, 0., 0., 0., .01, 0., 0., 0., .01]
        return msg
    msg.header.frame_id = cal.FRAME
    if topic == cal.STATUS:
        msg.state = cal.Status.TARGET_VALID
        msg.rgb_stamp = msg.depth_stamp = msg.header.stamp
    if topic == cal.TARGET:
        msg.detected = True
        msg.x_target, msg.z_target = .1, .5
    if topic == cal.TAG:
        msg.id = 255
        msg.pose.position.z = .35
        msg.pose.orientation.w, msg.pose.orientation.y = math.cos(angle), -math.sin(angle)
    return msg


def test_angles_named_stance_and_missing():
    args = cal.parse_args(['--namespace', 'robot/a'])
    assert args.discovery_timeout == 6
    assert cal.parse_args(['--namespace', 'r', '--discovery-timeout', '30']).discovery_timeout == 30
    assert args.duration == 3 and args.namespace == '/robot/a' and args.tag_id == 255
    streams = {key: cal.Stream(key) for key in cal.TOPICS}
    stand = cal.stand_pose()
    ts = 10 * cal.NS
    for i, yaw in enumerate((179., -179.)):
        ts += 20_000_000
        for topic, stream in streams.items():
            stream.receive(message(topic, ts, stand, yaw), ts, .02 * i, stand, 255)
    result = cal.report(streams, ts, .02, .1, args.namespace, 255)
    assert result['required_inputs_ok']
    assert result['max_stand_error_rad'] == pytest.approx(.04)
    assert result['imu_yaw_change_deg'] == pytest.approx(2.)
    assert abs(result['tag']['mean']['yaw_rad']) == pytest.approx(math.pi)
    assert result['tag']['sample_std']['yaw_rad'] == pytest.approx(math.radians(math.sqrt(2.)))
    assert result['target_mean_m'] == pytest.approx({'x': .1, 'z': .5})
    streams[cal.IMU], streams[cal.TARGET] = cal.Stream(cal.IMU), cal.Stream(cal.TARGET)
    result = cal.report(streams, ts, .02, .1, args.namespace, 255)
    assert result['required_inputs_ok']
    assert result['imu_yaw_change_deg'] is result['target_mean_m'] is None
    streams['lf_pos'] = cal.Stream('lf_pos')
    result = cal.report(streams, ts, .02, .1, args.namespace, 255)
    assert not result['required_inputs_ok'] and result['max_stand_error_rad'] is None
    assert result['topics']['lf_pos']['reason'] == 'missing'


def test_status_heartbeat_never_renews_or_repairs():
    ts = 10 * cal.NS
    status = cal.Stream(cal.STATUS)
    msg = message(cal.STATUS, ts, {})
    status.receive(msg, ts, 1., {}, 255)
    msg.target_hz = 20.
    status.receive(msg, ts + 100_000_000, 1.1, {}, 255)
    assert status.count == 1 and status.dropped['heartbeat'] == 1
    assert status.report(ts, 1.1, .2)['valid']
    assert status.report(ts, 1.3, .3)['reason'] == 'stale'
    assert status.report(ts + 300_000_000, 1.1, .3)['reason'] == 'stale'
    msg.state = cal.Status.FAULT
    status.receive(msg, ts, 1.11, {}, 255)
    assert status.error == 'FAULT' and not status.values
    msg.state = cal.Status.TARGET_VALID
    status.receive(msg, ts, 1.12, {}, 255)
    assert not status.report(ts, 1.12, .2)['valid']
    ts += 130_000_000
    status.receive(message(cal.STATUS, ts, {}), ts, 1.13, {}, 255)
    assert status.report(ts, 1.13, .2)['valid']


@pytest.mark.parametrize('offset', [0, -1, 100_000_001, -500_000_000, -10 * cal.NS])
def test_bad_stamps(offset):
    topic = cal.TAG
    ts = 10 * cal.NS
    stream = cal.Stream(topic)
    stream.receive(message(topic, ts, {}), ts, 1., {}, 255)
    stream.receive(message(topic, ts + offset, {}), ts + 100_000_000, 1.1, {}, 255)
    assert stream.error and not stream.values
    assert stream.count == 1 and stream.stamp == ts


@pytest.mark.parametrize('topic,bad', [
    ('lb_pos', lambda m: m.name.__setitem__(0, m.name[1])),
    ('rf_pos', lambda m: m.position.__setitem__(0, math.nan)),
    (cal.IMU, lambda m: setattr(m.orientation, 'w', 0.)),
    (cal.TARGET, lambda m: setattr(m, 'z_target', -1.)),
    (cal.TARGET, lambda m: setattr(m.header, 'frame_id', 'wrong')),
    (cal.STATUS, lambda m: setattr(m, 'target_hz', math.nan)),
    (cal.TAG, lambda m: setattr(m, 'id', 42)),
    (cal.TAG, lambda m: setattr(m, 'reprojection_error_px', 2.01)),
])
def test_latest_bad_frame_invalidates(topic, bad):
    ts = 10 * cal.NS
    stand = cal.stand_pose()
    stream = cal.Stream(topic)
    stream.receive(message(topic, ts, stand), ts, .1, stand, 255)
    assert stream.report(ts, .1, .1)['valid']
    msg = message(topic, ts + 1, stand)
    bad(msg)
    stream.receive(msg, ts + 1, .11, stand, 255)
    assert not stream.report(ts + 1, .11, .11)['valid']
    assert not stream.values and sum(stream.dropped.values()) == 1


@pytest.mark.parametrize('fault', [False, True])
def test_installed_synthetic_observer(monkeypatch, fault):
    pkg = 'grasp_hexapod_diagnostics'
    command = Path(get_package_prefix(pkg)) / 'lib' / pkg / 'hw_calibrate'
    ns = '/hexapod_sim/observe_' + uuid.uuid4().hex
    args = [str(command), '--namespace', ns, '--duration', '1.6']
    if not fault:
        args.append('--local-shm')
    for key, value in local_environment(not fault).items():
        monkeypatch.setenv(key, value)
    rclpy.init(args=[])
    node = rclpy.create_node('synthetic_streams', namespace=ns)
    try:
        stand = cal.stand_pose()
        pubs = {key: node.create_publisher(cls, key, qos_profile_sensor_data)
                for key, cls in cal.TOPICS.items()}
        with subprocess.Popen(args, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
            try:
                deadline = time.monotonic() + 14.
                release = None
                while proc.poll() is None and time.monotonic() < deadline:
                    # Hold back one required stream after its reader has matched.
                    if release is None and pubs[cal.TAG].get_subscription_count():
                        release = time.monotonic() + .65
                    waiting = not fault and (release is None or time.monotonic() < release)
                    stamp = node.get_clock().now().nanoseconds
                    for topic, pub in pubs.items():
                        if waiting and topic == cal.TAG:
                            continue
                        msg = message(topic, stamp, stand)
                        if waiting and topic == cal.TARGET:
                            msg.z_target = 8.  # Discovery data must not enter the mean.
                        if fault and topic == cal.STATUS:
                            msg.state = cal.Status.FAULT
                        pub.publish(msg)
                    time.sleep(.03)
                out, err = proc.communicate(timeout=1)
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait(timeout=2)
        assert proc.returncode == int(fault), (out, err)
        data = json.loads(out)
        assert data['namespace'] == ns and data['required_inputs_ok'] is not fault, (out, err)
        assert data['observation_s'] >= 1.6 and not data['unseen_at_start'], (out, err)
        if not fault:
            assert data['discovery_s'] >= .5, (out, err)
            assert data['topics'][cal.TAG]['valid_samples'] > 10, (out, err)
        print('discovery', data['discovery_s'], 'observation', data['observation_s'],
              'tag samples', data['topics'][cal.TAG]['valid_samples'], 'exit', proc.returncode)
        assert len(data['topics']) == 10
        assert data['max_stand_error_rad'] == pytest.approx(.04)
        assert data['tag']['mean']['z_m'] == pytest.approx(.35)
        if fault:
            assert data['topics'][cal.STATUS]['reason'] == 'FAULT'
            assert data['target_mean_m'] is None
        else:
            assert all(t['valid'] and t['valid_hz'] > 1 for t in data['topics'].values())
            assert data['target_mean_m']['z'] == pytest.approx(.5)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_skew_or_stopped_stream_never_produces_stance():
    streams = {key: cal.Stream(key) for key in cal.TOPICS}
    stand = cal.stand_pose()
    now = 10 * cal.NS
    for topic, stream in streams.items():
        stamp = now - 210_000_000 if topic == 'lf_pos' else now
        stream.receive(message(topic, stamp, stand), now, 1., stand, 255)
    result = cal.report(streams, now, 1., .2, '/example', 255)
    assert result['stance_reason'] == 'joint_stamp_skew'
    assert not result['required_inputs_ok'] and result['max_stand_error_rad'] is None
    result = cal.report(streams, now, 1.4, .5, '/example', 255)
    assert not result['required_inputs_ok'] and result['tag'] is None
    assert all(t['reason'] == 'stale' for t in result['topics'].values())


@pytest.mark.parametrize('timeout', [0., .2])
def test_installed_missing_instance(timeout):
    pkg = 'grasp_hexapod_diagnostics'
    command = Path(get_package_prefix(pkg)) / 'lib' / pkg / 'hw_calibrate'
    ns = '/hexapod_sim/absent_' + uuid.uuid4().hex
    run = subprocess.run([str(command), '--namespace', ns, '--duration', '.15',
                          '--discovery-timeout', str(timeout)], capture_output=True,
                         text=True, timeout=10)
    assert run.returncode == 1, (run.stdout, run.stderr)
    result = json.loads(run.stdout)
    assert result['discovery_s'] >= timeout and result['observation_s'] >= .15
    assert set(result['unseen_at_start']) == set(cal.TOPICS)
    assert not result['required_inputs_ok']
    assert all(t['reason'] == 'missing' for t in result['topics'].values())


def test_discovery_cannot_seed_status_or_refresh_fault(monkeypatch):
    from types import SimpleNamespace

    callbacks = {}
    clock = [10.]
    now = lambda: round(clock[0] * cal.NS)

    def spin_once(_node, timeout_sec):
        clock[0] += timeout_sec
        if not events:
            return
        for key, msg in events.pop(0):
            callbacks[key](msg)

    stand = cal.stand_pose()
    stamp = now()
    first = {k: message(k, stamp, stand) for k in cal.TOPICS}
    first[cal.TARGET].detected = False
    status = first[cal.STATUS]
    fault = message(cal.STATUS, stamp, stand)
    fault.state = cal.Status.FAULT
    # The last detection and the status heartbeat were generated before the gate.
    events = [list(first.items()), [(cal.STATUS, status), (cal.TAG, first[cal.TAG])],
              [(cal.STATUS, fault)], [(cal.STATUS, status)]]
    fake = SimpleNamespace(
        create_subscription=lambda _cls, key, cb, _qos: callbacks.update({key: cb}),
        resolve_topic_name=lambda key: '/r/' + key,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now())))
    monkeypatch.setattr(cal, 'rclpy', SimpleNamespace(ok=lambda: True, spin_once=spin_once))
    monkeypatch.setattr(cal, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    data = cal.observe(fake, cal.parse_args(['--namespace', 'r', '--duration', '.2']))
    assert data['discovery_s'] == pytest.approx(.05) and data['unseen_at_start'] == []
    assert not data['required_inputs_ok'] and data['perception_state'] is None and data['tag'] is None
    assert all(t['valid_samples'] == 0 and t['current_samples'] == 0 for t in data['topics'].values())
    assert data['topics'][cal.STATUS]['dropped']['FAULT'] == 1
