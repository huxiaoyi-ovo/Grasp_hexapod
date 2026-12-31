from pathlib import Path
import hashlib
import sys
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import onnxruntime as ort
import pytest
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException

from xiaolan_ros.camera import pixels
from xiaolan_ros.detector import CPU, CUDA, TRT, create_session
from xiaolan_ros.tag import AprilTag
from xiaolan_ros.target import measure
from xiaolan_ros.yolo_core import Letterbox, best_box
from xiaolan_yolo_detection.msg import XiaolanDetection


def test_onnx_cpu():
    root = Path(get_package_share_directory('xiaolan_yolo_detection'))
    session = create_session(root / 'models' / 'best.onnx', 'cpu', '')
    assert session.get_providers()[0] == CPU
    tensor, mapping = Letterbox(416).prepare(np.zeros((240, 320, 3), 'uint8'))
    output = session.run(None, {session.get_inputs()[0].name: tensor})[0]
    assert np.isfinite(output).all()
    assert best_box(output, mapping, .5) is None
    raw = np.array([[[208., 208., 130., 65., .9]]])
    assert best_box(raw, mapping, .5)[:4] == (110, 95, 100, 50)


def test_strides_endian_and_truncated_input():
    msg = Image(height=2, width=1, step=4, encoding='bgr8',
                data=b'\x01\x02\x03\x00\x04\x05\x06\x00')
    assert pixels(msg).tolist() == [[[3, 2, 1]], [[6, 5, 4]]]
    msg.encoding = '16UC1'
    msg.is_bigendian = 1
    assert pixels(msg).tolist() == [[258], [1029]]
    msg.step = 5
    with pytest.raises(ValueError):
        pixels(msg)


def test_tag_pose_and_rejections():
    tag = AprilTag()
    marker = (cv2.aruco.generateImageMarker(tag.dictionary, 255, 120)
              if hasattr(cv2.aruco, 'generateImageMarker')
              else cv2.aruco.drawMarker(tag.dictionary, 255, 120))
    rgb = np.full((240, 320, 3), 255, np.uint8)
    rgb[60:180, 100:220] = marker[:, :, None]
    k = np.array([[600., 0, 159.5], [0, 600., 119.5], [0, 0, 1.]])
    pos, q, error = tag.find(rgb, k, None)
    np.testing.assert_allclose(pos, [0, 0, 600 * .05 / 119], atol=.001)
    assert abs(q[0]) > .99 and error < 1
    assert AprilTag(254).find(rgb, k, None) is None
    warped = np.array([[100., 60], [219., 60], [219., 179], [100., 130]])
    assert tag.solve(warped, k, None) is None


@pytest.mark.parametrize('os_name,arch,threads,changes', [
    ('linux', 'aarch64', 6, [2]), ('linux', 'aarch64', 2, []),
    ('linux', 'aarch64', 1, []), ('linux', 'aarch64', 0, []),
    ('linux', 'x86_64', 6, []), ('darwin', 'aarch64', 6, []),
])
def test_tag_cli_thread_limit(monkeypatch, os_name, arch, threads, changes):
    import builtins
    import os
    import platform
    import runpy
    from ament_index_python.packages import get_package_prefix
    from xiaolan_ros import runtime, tag

    package = 'xiaolan_yolo_detection'
    script = Path(get_package_prefix(package)) / 'lib' / package / 'xiaolan_tag_node'
    events = []
    monkeypatch.setattr(sys, 'platform', os_name)
    monkeypatch.setattr(platform, 'machine', lambda: arch)
    monkeypatch.setattr(cv2, 'getNumThreads', lambda: threads)
    monkeypatch.setattr(cv2, 'setNumThreads', events.append)
    monkeypatch.setattr(runtime, 'run_node', events.append)
    keys = ('OPENCV_THREAD_POOL_ACTIVE_WAIT_WORKER', 'OPENCV_THREAD_POOL_ACTIVE_WAIT_MAIN')
    env = dict(os.environ)
    for key in keys:
        env.pop(key, None)
    if threads == 1:
        env.update(dict(zip(keys, ('23', '17'))))
    monkeypatch.setattr(os, 'environ', env)

    def options():
        return tuple(env.get(key) for key in keys)

    before = options()
    imports = []
    original = builtins.__import__

    def track(name, *args, **kwargs):
        if name in ('cv2', 'xiaolan_ros.runtime', 'xiaolan_ros.tag'):
            imports.append(options())
        return original(name, *args, **kwargs)

    monkeypatch.setattr(builtins, '__import__', track)
    runpy.run_path(str(script))
    assert not events and not imports and options() == before
    runpy.run_path(str(script), run_name='__main__')
    expected = ('0', '0') if os_name == 'linux' and arch == 'aarch64' and threads != 1 else before
    assert options() == expected and imports and all(setting == expected for setting in imports)
    assert events == changes + [tag.Tag]


@pytest.fixture
def tag_stream(monkeypatch):
    from xiaolan_ros import tag

    stream = SimpleNamespace(now=1_000_000_000, steady=0, called=[], sent=[])
    callbacks, timers = {}, []

    def stamped(msg, ms):
        msg.header.frame_id = 'camera'
        if ms is not None:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
                1_000_000_000 + ms * 1_000_000, 1_000_000_000)
        return msg

    def info(ms=None, fx=20.):
        return stamped(CameraInfo(width=2, height=2,
                                  k=[fx, 0., 1., 0., 20., 1., 0., 0., 1.]), ms)

    def image(ms=0):
        return stamped(Image(width=2, height=2, encoding='rgb8', step=6, data=bytes(12)), ms)

    def find(rgb, k, d):
        stream.called.append(k[0, 0])
        return (0., 0., .4), (0., 0., 0., 1.), .2

    monkeypatch.setattr(tag, 'monotonic_ns', lambda: stream.steady)
    monkeypatch.setattr(tag, 'AprilTag', lambda id_, size: SimpleNamespace(tag_id=id_, find=find))
    monkeypatch.setattr(tag.Node, '__init__', lambda *args: None)
    monkeypatch.setattr(tag.Node, 'get_clock', lambda _: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=stream.now)))
    monkeypatch.setattr(tag.Node, 'declare_parameter', lambda _, k, v: SimpleNamespace(value=v))
    monkeypatch.setattr(tag.Node, 'create_subscription',
                        lambda _, kind, topic, cb, qos: callbacks.update({kind: cb}))
    monkeypatch.setattr(tag.Node, 'create_publisher',
                        lambda *args: SimpleNamespace(publish=stream.sent.append))
    monkeypatch.setattr(tag.Node, 'create_timer', lambda _, period, cb: timers.append((period, cb)))
    stream.node = tag.Tag()
    (period, stream.tick), = timers
    assert period == .01
    stream.info, stream.image = info, image
    stream.camera, stream.receive = callbacks[CameraInfo], callbacks[Image]
    return stream


@pytest.mark.parametrize('image_first', [False, True])
@pytest.mark.parametrize('stamp', [None, 0])
def test_tag_immediate_pair_once(tag_stream, stamp, image_first):
    s = tag_stream
    image, info = s.image(), s.info(stamp)
    if image_first:
        s.receive(image)
        assert s.node.pending is image
        s.camera(info)
    else:
        s.camera(info)
        s.receive(image)
    assert s.called == [20.] and s.node.pending is None
    assert len(s.sent) == 1 and s.sent[0].id == 255 and s.sent[0].header == image.header
    s.steady += 10_000_000
    s.camera(info)
    s.receive(image)
    s.receive(s.image(-1))
    s.tick()
    assert s.called == [20.] and s.node.pending is None


def test_tag_near_before_static_and_exact_before_near(tag_stream):
    s = tag_stream
    s.camera(s.info(None, 10.))
    s.camera(s.info(-5, 15.))
    s.receive(s.image())
    assert not s.called and s.node.pending is not None
    s.camera(s.info(0, 25.))
    assert s.called == [25.] and s.node.pending is None
    s.steady += 10_000_000
    s.receive(s.image(10))
    s.camera(s.info(8, 30.))
    assert s.called == [25.]
    s.tick()
    assert s.called == [25., 30.] and s.node.pending is None


def test_tag_latest_only_and_shared_rate_limit(tag_stream):
    s = tag_stream
    s.camera(s.info())
    s.receive(s.image())
    for i in range(1, 10):
        s.steady += 1_000_000
        s.receive(s.image(i))
        s.tick()
    s.receive(s.image(6))
    assert len(s.called) == 1 and s.node.pending.header == s.image(9).header
    s.steady = 10_000_000
    s.tick()
    assert len(s.called) == 2 and s.sent[-1].header == s.image(9).header
    s.receive(s.image(10))
    assert len(s.called) == 2
    s.steady = 20_000_000
    s.receive(s.image(20))
    s.tick()
    assert len(s.called) == 3 and s.sent[-1].header == s.image(20).header
    assert s.node.pending is None


def test_tag_timeout_and_bad_pair(tag_stream):
    s = tag_stream
    s.receive(s.image(-251))
    s.receive(s.image(51))
    assert s.node.pending is None
    s.receive(s.image())
    s.camera(s.info(-26))
    s.tick()
    assert s.node.pending is not None
    s.now += 251_000_000
    s.tick()
    assert s.node.pending is None and not s.sent
    s.camera(s.info())
    image = s.image(251)
    image.step = 1
    s.receive(image)
    assert s.node.pending is None and not s.called
    s.steady += 10_000_000
    s.camera(s.info(252, 0.))
    s.receive(s.image(252))
    assert s.node.pending is None and not s.called and not s.sent


def test_sparse_needs_explicit_transform():
    det = XiaolanDetection(image_width=80, image_height=60, detected=True, confidence=.9,
                           bbox_x=30, bbox_y=20, bbox_width=20, bbox_height=20,
                           center_u=40, center_v=30)
    det.header.frame_id = 'color'
    depth = Image(width=80, height=60, encoding='32FC1', step=320,
                  data=np.full((60, 80), .6, '<f4').tobytes())
    depth.header.frame_id = 'depth'
    di, ci = CameraInfo(), CameraInfo()
    for info, frame in [(di, 'depth'), (ci, 'color')]:
        info.header.frame_id = frame
        info.width, info.height = 80, 60
        info.k = [60., 0., 40., 0., 60., 30., 0., 0., 1.]
    buffer = Buffer()
    with pytest.raises(ValueError, match='NOT_COLOR_ALIGNED'):
        measure(det, depth, di, ci, False, buffer)
    with pytest.raises(TransformException):
        measure(det, depth, di, ci, True, buffer)
    tf = TransformStamped(child_frame_id='depth')
    tf.header.frame_id = 'color'
    tf.transform.rotation.w = 1.
    tf.transform.translation.x = .02
    buffer.set_transform_static(tf, 'test')
    result, reason = measure(det, depth, di, ci, True, buffer)
    assert reason == 'MEASURED'
    np.testing.assert_allclose(result, [0., .6], atol=1e-6)


@pytest.mark.parametrize('backend', ['cuda', 'tensorrt'])
def test_missing_provider_is_fatal(monkeypatch, backend):
    monkeypatch.setattr(ort, 'get_available_providers', lambda: [CPU])
    with pytest.raises(RuntimeError, match='requires'):
        create_session(Path('absent'), backend, '')


def test_silent_constructor_fallback_rejected(monkeypatch):
    monkeypatch.setattr(ort, 'get_available_providers', lambda: [CPU, CUDA])
    session = SimpleNamespace(disable_fallback=lambda: None, get_providers=lambda: [CPU])
    monkeypatch.setattr(ort, 'InferenceSession', lambda *a, **kw: session)
    with pytest.raises(RuntimeError, match='session activated'):
        create_session(Path('absent'), 'cuda', '')


def test_trt_cache_and_runtime_contract(monkeypatch, tmp_path):
    model = tmp_path / 'model.onnx'
    model.write_bytes(b'test graph')
    root = tmp_path / 'trusted'
    identity = hashlib.sha256(model.read_bytes()).hexdigest()[:16]
    cache = root / f'{identity}-{ort.__version__}-10.3-fp16'
    monkeypatch.setattr(ort, 'get_available_providers', lambda: [TRT, CUDA, CPU])
    monkeypatch.setitem(sys.modules, 'tensorrt', SimpleNamespace(__version__='10.3'))
    calls = []

    def run(_, inputs):
        assert calls == ['disabled']
        assert inputs['images'].shape == (1, 3, 416, 416)
        calls.append('warmed')
        return [np.zeros((1, 1, 5))]

    def factory(path, options, providers):
        assert path == str(model)
        assert (options.intra_op_num_threads, options.inter_op_num_threads) == (2, 1)
        assert providers == [(TRT, dict(trt_fp16_enable=True, trt_engine_cache_enable=True,
                                        trt_engine_cache_path=str(cache.resolve()),
                                        trt_max_workspace_size=536870912,
                                        trt_builder_optimization_level=3)), CUDA, CPU]
        return SimpleNamespace(disable_fallback=lambda: calls.append('disabled'),
                               get_providers=lambda: [TRT, CUDA, CPU],
                               get_inputs=lambda: [SimpleNamespace(name='images')], run=run)

    monkeypatch.setattr(ort, 'InferenceSession', factory)
    with pytest.raises(ValueError, match='engine_cache_dir'):
        create_session(model, 'tensorrt', '')
    create_session(model, 'tensorrt', str(root))
    assert cache.is_dir() and calls == ['disabled', 'warmed']
    root.chmod(0o777)
    with pytest.raises(ValueError, match='cache'):
        create_session(model, 'tensorrt', str(root))


@pytest.mark.parametrize('case', [
    'normal', 'keyboard', 'external', 'closed', 'active', 'other_rcl', 'runtime',
    'constructor', 'destroy',
])
def test_vision_shutdown(monkeypatch, case):
    from rclpy.executors import ExternalShutdownException
    from rclpy.impl.implementation_singleton import rclpy_implementation as rcl
    from grasp_hexapod_runtime import runner
    from xiaolan_ros import runtime

    wait_error = 'failed to initialize wait set: the given context is not valid, at wait.c:1'
    errors = {
        'keyboard': KeyboardInterrupt(),
        'external': ExternalShutdownException(),
        'closed': rcl.RCLError(wait_error),
        'active': rcl.RCLError(wait_error),
        'other_rcl': rcl.RCLError('failed to initialize wait set: invalid size'),
        'runtime': RuntimeError(wait_error),
        'constructor': ValueError('model parameter rejected'),
        'destroy': RuntimeError('destroy failed'),
    }
    events = []

    def destroy():
        events.append('destroy')
        if case == 'destroy':
            raise errors[case]

    def factory():
        events.append('create')
        if case == 'constructor':
            raise errors[case]
        return SimpleNamespace(context=SimpleNamespace(ok=lambda: case == 'active'),
                               destroy_node=destroy)

    def spin(timeout_sec):
        assert 0 < timeout_sec <= .05
        events.append('spin')
        if case not in ('normal', 'destroy'):
            raise errors[case]

    monkeypatch.setattr(runner, 'SingleThreadedExecutor', lambda context: SimpleNamespace(
        add_node=lambda node: True, remove_node=lambda node: None,
        spin_once=spin, shutdown=lambda: None))
    monkeypatch.setattr(runner, 'rclpy', SimpleNamespace(
        init=lambda **kw: events.append('init'), ok=lambda: 'spin' not in events,
        try_shutdown=lambda: events.append('shutdown')))
    if case in ('normal', 'keyboard', 'external', 'closed'):
        runtime.run_node(factory)
    else:
        with pytest.raises(type(errors[case])) as exc:
            runtime.run_node(factory)
        assert exc.value is errors[case]
    expected = ['init', 'create']
    if case != 'constructor':
        expected.extend(['spin', 'destroy'])
    assert events == expected + ['shutdown']


@pytest.mark.parametrize('backend', ['cpu', 'cuda', 'tensorrt', 'tensorrt_native'])
def test_detector_launch_options(backend, monkeypatch):
    import runpy
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros import actions

    launch = Path(get_package_share_directory('xiaolan_yolo_detection')) / 'launch/xiaolan_yolo.launch.py'
    # Use a real launch action to capture node options before any process is started.
    from launch.actions import LogInfo

    captured = []

    def record(**kwargs):
        captured.append(kwargs)
        return LogInfo(msg='unused')

    monkeypatch.setattr(actions, 'Node', record)
    description = runpy.run_path(str(launch))['generate_launch_description']()
    context = LaunchContext()
    if backend != 'cpu':
        context.launch_configurations.update(backend=backend, engine_cache_dir='/private/cache')
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    params, = [a['parameters'][0] for a in captured if a['executable'] == 'xiaolan_yolo_node']
    assert params['backend'].evaluate(context) == backend
    assert params['engine_cache_dir'].evaluate(context) == ('' if backend == 'cpu' else '/private/cache')


@pytest.mark.parametrize('failure', ['none', 'setup', 'infer'])
def test_native_detector_ros_adapter(monkeypatch, failure):
    from xiaolan_ros import detector, native

    events, output = [], []
    params = dict(backend='tensorrt_native', engine_cache_dir='/private/cache')

    class Fake:
        def __init__(self, path):
            assert path == '/private/cache'
            self.input_tensor = np.empty(native.INPUT, np.float32)
            self.zero_copy = True

        def infer(self, tensor):
            assert tensor is self.input_tensor
            assert tensor.shape == native.INPUT and tensor.dtype == np.float32
            if failure == 'infer':
                raise RuntimeError('inference error')
            raw = np.zeros(native.OUTPUT, np.float32)
            raw[0, :, 0] = [208., 208., 130., 65., .9]
            return raw

        def close(self):
            events.append('close')

    def timer(self, period, callback):
        if failure == 'setup':
            raise RuntimeError('timer error')

    monkeypatch.setattr(cv2, 'setNumThreads', lambda _: None)
    monkeypatch.setattr(native, 'NativeDetector', Fake)
    monkeypatch.setattr(detector, 'create_session', lambda *a: pytest.fail('ORT fallback'))
    monkeypatch.setattr(detector, 'fresh', lambda *a: True)
    monkeypatch.setattr(detector.Node, '__init__', lambda *a: None)
    monkeypatch.setattr(detector.Node, 'declare_parameter',
                        lambda _, name, default: SimpleNamespace(value=params.get(name, default)))
    monkeypatch.setattr(detector.Node, 'get_logger', lambda _: SimpleNamespace(info=events.append))
    monkeypatch.setattr(detector.Node, 'create_subscription', lambda *a: None)
    monkeypatch.setattr(detector.Node, 'create_publisher', lambda *a: SimpleNamespace(publish=output.append))
    monkeypatch.setattr(detector.Node, 'create_timer', timer)
    monkeypatch.setattr(detector.Node, 'destroy_node', lambda _: events.append('destroy'))
    if failure == 'setup':
        with pytest.raises(RuntimeError, match='timer error'):
            detector.Detector()
    else:
        node = detector.Detector()
        node.receive(Image(width=320, height=240, encoding='rgb8', step=960, data=bytes(960 * 240)))
        node.infer()
        node.destroy_node()
        result, = output
        if failure == 'infer':
            assert not result.detected and result.reason == 'inference error'
        else:
            assert result.detected and result.reason == 'DETECTED'
            assert (result.bbox_x, result.bbox_y, result.bbox_width, result.bbox_height) == (110, 95, 100, 50)
    assert 'Native TensorRT' in events[0] and events[1:] == ['close', 'destroy']
    assert 'zero_copy=True' in events[0]


@pytest.mark.parametrize('backend', ['cpu', 'cuda', 'tensorrt', 'tensorrt_native'])
def test_detector_arrival_and_timer_budget(monkeypatch, backend):
    from xiaolan_ros import detector, native

    timers, receivers, threads, seen = [], [], [], []
    settings = {'backend': backend, 'engine_cache_dir': '/private/cache'}
    session = SimpleNamespace(get_providers=lambda: [backend],
                              get_inputs=lambda: [SimpleNamespace(name='images')])
    monkeypatch.setattr(detector, 'create_session', lambda *a: session)
    monkeypatch.setattr(native, 'NativeDetector', lambda _: SimpleNamespace(
        input_tensor=np.empty(native.INPUT, np.float32), zero_copy=False, close=lambda: None))
    monkeypatch.setattr(cv2, 'setNumThreads', threads.append)
    monkeypatch.setattr(detector.Node, '__init__', lambda *a: None)
    monkeypatch.setattr(detector.Node, 'declare_parameter',
                        lambda _, k, default: SimpleNamespace(value=settings.get(k, default)))
    monkeypatch.setattr(detector.Node, 'get_logger', lambda _: SimpleNamespace(info=lambda _: None))
    monkeypatch.setattr(detector.Node, 'create_subscription',
                        lambda _, kind, topic, cb, qos: receivers.append(cb))
    monkeypatch.setattr(detector.Node, 'create_publisher', lambda *a: None)
    monkeypatch.setattr(detector.Node, 'create_timer', lambda _, dt, cb: timers.append((dt, cb)))
    monkeypatch.setattr(detector.Node, 'destroy_node', lambda _: None)

    def infer(self):
        if self.latest is not None:
            seen.append(self.latest)
            self.latest = None

    monkeypatch.setattr(detector.Detector, 'infer', infer)
    observer = detector.Detector()
    receive, = receivers
    (period, tick), = timers
    assert period == 1 / 15
    receive(1)
    if backend == 'tensorrt_native':
        assert threads == [1] and seen == [1] and observer._credits == 0
        receive(2)
        receive(3)
        assert seen == [1] and observer.latest == 3
        tick()
        assert seen == [1, 3] and observer.latest is None
        for _ in range(6):
            tick()
        assert observer._credits == 2 and seen == [1, 3]
        receive(4)
        receive(5)
        receive(6)
        receive(7)
        assert seen == [1, 3, 4, 5] and observer.latest == 7
        tick()
        assert seen == [1, 3, 4, 5, 7] and observer.latest is None
        tick()
        receive(8)
        tick()
        receive(9)
        assert seen == [1, 3, 4, 5, 7, 8, 9]
    else:
        assert not threads and not seen
        receive(2)
        assert observer.latest == 2 and not seen
        tick()
        tick()
        assert seen == [2] and observer.latest is None
        receive(3)
        assert seen == [2]
        tick()
        assert seen == [2, 3]
    observer.destroy_node()


@pytest.mark.parametrize('bgr', [False, True])
@pytest.mark.parametrize('padding', [0, 17])
def test_native_letterbox_matches_original_both_strides(bgr, padding):
    from xiaolan_ros.detector import _NativeLetterbox
    from xiaolan_ros.native import INPUT

    tensor = np.empty(INPUT, np.float32)
    prepare, reference = _NativeLetterbox(tensor), Letterbox(416)
    rng = np.random.default_rng(211)
    for height, width in ((480, 848), (480, 640), (367, 211), (416, 416), (187, 695), (17, 28)):
        raw = rng.integers(0, 256, (height, 3 * width + padding), dtype=np.uint8)
        before = raw.copy()
        rgb = raw[:, :3 * width].reshape(height, width, 3)
        if bgr:
            rgb = rgb[:, :, ::-1]
        expected, mapping = reference.prepare(rgb)
        result, actual = prepare.prepare(rgb)
        assert actual == mapping and result is tensor
        assert np.array_equal(result, expected)
        assert np.array_equal(raw, before)
