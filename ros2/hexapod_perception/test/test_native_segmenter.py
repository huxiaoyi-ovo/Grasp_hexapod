"""Offline segmentation contracts using synthetic network outputs and a fake CUDA Graph."""

from pathlib import Path
import runpy
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
import cv2
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, LogInfo
from launch_ros import actions
import numpy as np
import pytest

from hexapod_perception import native_segmenter as native, node, trt_engine as trt


def blank():
    return {name: np.zeros(shape, dtype=np.float32) for name, shape in native.OUTPUTS.items()}


def instance(outputs, index, cls, score, rect, plane=0):
    x1, y1, x2, y2 = rect
    det = outputs['output0'][0, :, index]
    det[:4] = [(x1+x2)/2, (y1+y2)/2, x2-x1, y2-y1]
    det[4+cls] = score
    det[8+plane] = 1.


def test_native_nms_class_ties_limits_and_boundary():
    boxes = np.array([[0., 0., 17., 10.], [0., 0., 17., 10.], [0., 0., 17., 10.],
                      [3., 0., 20., 10.], [2.9, 0., 19.9, 10.]], np.float32)
    scores = np.ones(len(boxes), np.float32)
    classes = np.array([0, 1, 0, 0, 0])
    # Equal-score ties keep the first instance. IoU exactly .7 remains.
    assert native.nms(boxes, scores, classes).tolist() == [0, 1, 3]
    scores[2] = 2.
    assert native.nms(boxes, scores, classes).tolist() == [2, 1, 3]
    starts = 2 * np.arange(305, dtype=np.float32)
    boxes = np.column_stack((starts, starts, starts + 1, starts + 1))
    assert native.nms(boxes, np.ones(305), np.zeros(305)).tolist() == list(range(300))


def test_empty_threshold_and_zero_logits():
    outputs = blank()
    instance(outputs, 0, 0, .15, (120, 80, 200, 180))
    instance(outputs, 1, 1, .8, (240, 80, 360, 180), plane=1)
    outputs['output1'][0, 0] = 1.
    masks, scores = native.postprocess(outputs, (480, 640))
    assert list(masks) == list(trt.NAMES.values())
    assert all(not m.any() and m.dtype == bool for m in masks.values())
    assert all(s == 0. for s in scores.values())
    outputs['output0'][0, 4, 0] = np.nextafter(np.float32(.15), np.float32(1.))
    masks, scores = native.postprocess(outputs, (480, 640))
    assert masks['board'][100, 150] and scores['board'] > .15


def test_native_class_and_overlap_rules():
    outputs = blank()
    outputs['output1'][0, 0] = 1.
    instance(outputs, 0, 0, .5, (400, 100, 500, 200))
    instance(outputs, 1, 0, .9, (80, 80, 220, 220))
    instance(outputs, 2, 1, .8, (120, 120, 180, 180))
    instance(outputs, 3, 1, .99, (300, 200, 380, 280), plane=1)  # Empty prototype.
    for cls in (2, 3):
        instance(outputs, 4*cls, cls, .4, (120, 120, 140, 140))
        instance(outputs, 4*cls+1, cls, .6, (180, 180, 200, 200))
    masks, scores = native.postprocess(outputs, (480, 640))
    assert scores == pytest.approx(dict(board=.9, platform_robot=.8, front_feature=.6,
                                        top_green_feature=.6))
    assert masks['board'][100, 100] and not masks['board'][150, 150]
    assert not masks['board'][150, 450] and masks['platform_robot'][150, 150]
    assert not (masks['board'] & masks['platform_robot']).any()
    for cls in ('front_feature', 'top_green_feature'):
        assert masks[cls][130, 130] and masks[cls][190, 190] and not masks[cls][160, 160]


@pytest.mark.parametrize('width', [640, 848])
def test_native_crop_restore_and_erode(width):
    outputs = blank()
    outputs['output1'][0, 0, 31:55, 24:48] = 1.
    outputs['output1'][0, 0, 62:70, 19:24] = 1.  # Detached fragment.
    outputs['output1'][0, 0, 1:11, 20:50] = 1.  # Inside top padding for 848.
    instance(outputs, 0, 1, .7, (72.1, -16., 181., 401.))
    instance(outputs, 1, 2, .7, (72.1, -16., 181., 401.))
    masks, _ = native.postprocess(outputs, (480, width))
    # Pixel test from the original float box inequalities, without integer slicing.
    y, x = np.indices((120, 160))
    inside = (x*4 >= 72.1) & (x*4 < 181.) & (y*4 < 401.)
    logits = outputs['output1'][0, 0] * inside
    raw = (cv2.resize(logits, (640, 480), interpolation=cv2.INTER_LINEAR) > 0.).astype(np.uint8)
    if width == 848:
        raw = cv2.resize(raw[59:421], (848, 480), interpolation=cv2.INTER_NEAREST)
    expected = cv2.erode(raw, np.ones((5, 5), np.uint8)).astype(bool)
    np.testing.assert_array_equal(masks['front_feature'], expected)
    assert masks['front_feature'][:50].any() == (width == 640)
    assert masks['platform_robot'].sum() < expected.sum()
    np.testing.assert_array_equal(masks['platform_robot'], node._largest_connected_component(expected))


@pytest.mark.parametrize('key', ['output0', 'output1'])
@pytest.mark.parametrize('bad', [np.nan, np.inf, -np.inf])
def test_nonfinite_rejected_even_without_detections(key, bad):
    outputs = blank()
    outputs[key].flat[-1] = bad
    with pytest.raises(RuntimeError, match=key):
        native.postprocess(outputs, (480, 640))


@pytest.mark.parametrize('width', [640, 848])
def test_rgb_normalization_without_channel_swap(width):
    rgb = np.arange(480 * width * 3, dtype=np.uint8).reshape(480, width, 3)
    tensor = np.empty(native.INPUT, np.float32)
    native.prepare(rgb, tensor)
    if width == 848:
        reference = np.full((480, 640, 3), 114, np.uint8)
        reference[59:421] = cv2.resize(rgb, (640, 362), interpolation=cv2.INTER_LINEAR)
    else:
        reference = rgb
    np.testing.assert_array_equal(tensor[0], reference.transpose(2, 0, 1).astype(np.float32) / 255)


@pytest.mark.parametrize('shape,dtype', [((480, 800, 3), np.uint8), ((480, 640, 4), np.uint8),
                                         ((480, 640), np.uint8), ((480, 640, 3), np.float32)])
def test_unexpected_input_rejected(shape, dtype):
    with pytest.raises(ValueError):
        native.prepare(np.zeros(shape, dtype), np.empty(native.INPUT, np.float32))


@pytest.mark.parametrize('backend', ['auto', 'tensorrt_native', 'bad'])
def test_launch_arguments(monkeypatch, backend):
    captured = []

    def record(**kwargs):
        captured.append(kwargs)
        return LogInfo(msg='unused')

    monkeypatch.setattr(actions, 'Node', record)
    launch = Path(get_package_share_directory('hexapod_perception')) / 'launch/perception.launch.py'
    description = runpy.run_path(str(launch))['generate_launch_description']()
    context = LaunchContext()
    if backend != 'auto':
        context.launch_configurations.update(segmentation_backend=backend, device='cuda:0',
                                             trust_model='true', model_path='/private/x.engine')
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            if action.name == 'segmentation_backend' and backend == 'bad':
                with pytest.raises(RuntimeError):
                    action.execute(context)
                return
            action.execute(context)
    item, = captured
    params = {k: v.evaluate(context) for k, v in item['parameters'][0].items()}
    assert params['segmentation_backend'] == backend
    assert params['trust_model'] is (backend != 'auto')
    assert params['device'] == ('cpu' if backend == 'auto' else 'cuda:0')
    assert params['model_path'] == ('' if backend == 'auto' else '/private/x.engine')


@pytest.mark.parametrize('failure', ['none', 'setup', 'infer', 'output'])
def test_native_node_lifetime_and_errors(monkeypatch, failure):
    events = []
    params = dict(segmentation_backend='tensorrt_native', model_path='/private/demo.engine',
                  trust_model=True, device='cuda:0')

    def validate(path, *, native, with_size):
        assert native and with_size and str(path) == params['model_path']
        return trt.SIZE, b'payload'

    class Graph:
        def __init__(self, payload, shape, outputs):
            assert payload == b'payload' and shape == native.INPUT and outputs == native.OUTPUTS
            self.input_tensor = np.empty(shape, np.float32)
            events.append('bound')

        def infer(self, tensor):
            assert tensor is self.input_tensor
            assert tensor.flags.c_contiguous and tensor.dtype == np.float32
            if failure == 'infer':
                raise RuntimeError('inference failed')
            outputs = blank()
            if failure == 'output':
                outputs['output1'].flat[0] = np.nan
            return outputs

        def close(self):
            events.append('close')

    def timer(*_):
        if failure == 'setup':
            raise RuntimeError('timer failed')

    monkeypatch.setattr(native, 'check_engine', validate)
    monkeypatch.setattr(native, 'TensorRTGraph', Graph)
    monkeypatch.setattr(cv2, 'setNumThreads', lambda n: events.append(n))
    monkeypatch.setattr(node, 'YoloSegmenter', lambda *a: pytest.fail('fallback'))
    monkeypatch.setattr(node, 'Buffer', object)
    monkeypatch.setattr(node, 'TransformListener', lambda *a: None)
    monkeypatch.setattr(node.Node, '__init__', lambda *a: None)
    monkeypatch.setattr(node.Node, 'declare_parameter',
                        lambda _, key, default: SimpleNamespace(value=params.get(key, default)))
    monkeypatch.setattr(node.Node, 'get_logger', lambda _: SimpleNamespace(info=events.append))
    monkeypatch.setattr(node.Node, 'create_publisher', lambda *a: None)
    monkeypatch.setattr(node.Node, 'create_subscription', lambda *a: None)
    monkeypatch.setattr(node.Node, 'create_timer', timer)
    monkeypatch.setattr(node.Node, 'destroy_node', lambda _: events.append('destroy'))
    if failure == 'setup':
        with pytest.raises(RuntimeError, match='timer failed'):
            node.PerceptionNode()
        assert events == [1, 'bound', 'close', 'destroy']
        return
    observer = node.PerceptionNode()
    assert events[:2] == [1, 'bound'] and 'CUDA Graph warmup complete' in events[2]
    rgb = np.zeros((480, 640, 3), np.uint8)
    assert observer.segmenter.inference_ms is None
    ticks = iter((123_000_000, 135_345_000))
    monkeypatch.setattr(native, 'monotonic_ns', lambda: next(ticks))
    if failure == 'none':
        masks, scores = observer.segmenter(rgb)
        assert observer.segmenter.inference_ms == pytest.approx(12.345)
        assert not any(scores.values()) and not any(m.any() for m in masks.values())
    else:
        with pytest.raises(RuntimeError):
            observer.segmenter(rgb)
        assert observer.segmenter.inference_ms is None
        with pytest.raises(RuntimeError, match='closed'):
            observer.segmenter(rgb)
    observer.destroy_node()
    assert events[3:] == ['close', 'destroy']


@pytest.fixture
def pairing(monkeypatch):
    """Exercise the installed subscription and timer callbacks with a fixed ROS clock."""
    settings = {'segmentation_backend': 'tensorrt_native'}
    callbacks, timers, frames, errors = {}, [], [], []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10 * 10**9))
    monkeypatch.setattr(node, 'load_model', lambda *a: object())
    monkeypatch.setattr(node, 'Buffer', object)
    monkeypatch.setattr(node, 'TransformListener', lambda *a: None)
    monkeypatch.setattr(node.Node, '__init__', lambda *a: None)
    monkeypatch.setattr(node.Node, 'declare_parameter',
                        lambda _, key, default: SimpleNamespace(value=settings.get(key, default)))
    monkeypatch.setattr(node.Node, 'get_logger', lambda _: SimpleNamespace(info=lambda _: None))
    monkeypatch.setattr(node.Node, 'get_clock', lambda _: clock)
    monkeypatch.setattr(node.Node, 'create_publisher', lambda *a: None)
    monkeypatch.setattr(node.Node, 'create_subscription',
                        lambda _, kind, topic, cb, qos: callbacks.update({topic: cb}))
    monkeypatch.setattr(node.Node, 'create_timer', lambda _, dt, cb: timers.append((dt, cb)))
    monkeypatch.setattr(node.Node, 'destroy_node', lambda _: None)
    monkeypatch.setattr(node, 'time', SimpleNamespace(monotonic=lambda: 10.))

    def create(backend='tensorrt_native'):
        settings['segmentation_backend'] = backend
        observer = node.PerceptionNode()
        observer.frame = lambda rgb, depth, info, _: frames.append(
            tuple(node.stamp_ns(m) // 10**6 for m in (rgb, depth, info)))
        observer.invalid = errors.append
        (period, tick), = timers
        assert period == .02

        def send(key, ms):
            topics = {'c': 'camera/color/image_raw', 'd': 'camera/depth/image_raw',
                      'i': 'camera/color/camera_info'}
            msg = node.CameraInfo() if key == 'i' else node.Image()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ms * 10**6, 10**9)
            callbacks[topics[key]](msg)

        return observer, send, tick, frames, errors

    return create


@pytest.mark.parametrize('order', ['cdi', 'cid', 'dci', 'dic', 'icd', 'idc'])
@pytest.mark.parametrize('info', [0, 9950])
def test_exact_pair_on_last_arrival(pairing, order, info):
    observer, send, tick, frames, errors = pairing()
    for key in order:
        assert not frames
        send(key, info if key == 'i' else 9950)
    assert frames == [(9950, 9950, info)]
    tick()
    assert len(frames) == 1 and not errors
    send('d', 9970)
    send('i', 9970)
    tick()
    assert len(frames) == 1
    observer.destroy_node()


@pytest.mark.parametrize('backend,depth,info', [
    ('auto', 9950, 9950), ('tensorrt_native', 9970, 9950), ('tensorrt_native', 9950, 9930)])
def test_near_or_original_model_waits_for_timer(pairing, backend, depth, info):
    observer, send, tick, frames, errors = pairing(backend)
    send('d', depth)
    send('c', 9950)
    send('i', info)
    assert not frames
    tick()
    assert frames == [(9950, depth, info)] and not errors
    tick()
    assert len(frames) == 1
    observer.destroy_node()


def test_early_trigger_preserves_stale_order_and_timeout(pairing):
    observer, send, tick, frames, errors = pairing()
    send('i', 0)
    for stamp in (9700, 9900, 9900, 9890, 9980):
        send('c', stamp)
        send('d', stamp)
        tick()
    assert frames == [(9900, 9900, 0), (9980, 9980, 0)]
    assert errors == ['STALE_OR_OUT_OF_ORDER_RGB'] * 3
    send('c', 10040)
    tick()
    assert len(frames) == 2 and len(observer.colors.frames) == 1
    observer.last_update -= .251
    tick()
    assert errors[-1] == 'RGBD_OR_MASK_TIMEOUT' and len(frames) == 2
    observer.destroy_node()


def test_wide_native_bindings_and_pixels(monkeypatch):
    shape = (1, 3, 384, 640)
    outputs = {'output0': (1, 40, 5040), 'output1': (1, 32, 96, 160)}
    arrays = {key: np.zeros(dims, np.float32) for key, dims in outputs.items()}
    arrays['output1'][0, 0, 1:96, 20:60] = 1.
    instance(arrays, 0, 2, .81, (88.5, -2., 213., 512.))
    rgb = np.arange(480 * 848 * 3, dtype=np.uint8).reshape(480, 848, 3)
    expected = np.full((384, 640, 3), 114, np.uint8)
    expected[11:373] = cv2.resize(rgb, (640, 362), interpolation=cv2.INTER_LINEAR)
    calls = []

    class Graph:
        def __init__(self, payload, dims, results):
            assert payload == b'wide' and dims == shape and results == outputs
            self.input_tensor = np.empty(dims, np.float32)

        def infer(self, tensor):
            assert tensor is self.input_tensor
            np.testing.assert_array_equal(tensor[0], expected.transpose(2, 0, 1).astype(np.float32) / 255)
            calls.append('infer')
            return arrays

        def close(self):
            calls.append('close')

    monkeypatch.setattr(cv2, 'setNumThreads', lambda n: None)
    monkeypatch.setattr(native, 'check_engine', lambda *a, **kw: (trt.WIDE_SIZE, b'wide'))
    monkeypatch.setattr(native, 'TensorRTGraph', Graph)
    model = native.NativeSegmenter(Path('/private/test.engine'))
    assert model.input_sizes == ((480, 848),)
    masks, scores = model(rgb)
    assert scores['front_feature'] == pytest.approx(.81)
    plane = arrays['output1'][0, 0].copy()
    plane[:, :23] = plane[:, 54:] = 0.
    reference = (cv2.resize(plane, (640, 384), interpolation=cv2.INTER_LINEAR) > 0.).astype(np.uint8)
    reference = cv2.resize(reference[11:373], (848, 480), interpolation=cv2.INTER_NEAREST)
    reference = cv2.erode(reference, np.ones((5, 5), np.uint8))
    np.testing.assert_array_equal(masks['front_feature'], reference.astype(bool))
    with pytest.raises(ValueError):
        model(np.zeros((480, 640, 3), np.uint8))
    assert model.inference_ms is None
    assert calls == ['infer', 'close']
    for name in outputs:
        with pytest.raises(RuntimeError, match=name):
            native.postprocess({**arrays, name: blank()[name]}, (480, 848), trt.WIDE_SIZE)


@pytest.mark.parametrize('bgr', [False, True])
@pytest.mark.parametrize('padding', [0, 13])
@pytest.mark.parametrize('width,height', [(640, 480), (848, 480), (848, 384)])
def test_preprocess_exact_source_planes(width, height, padding, bgr):
    rng = np.random.default_rng(337)
    raw = rng.integers(0, 256, (480, 3 * width + padding), dtype=np.uint8)
    before = raw.copy()
    rgb = raw[:, :3 * width].reshape(480, width, 3)
    if bgr:
        rgb = rgb[:, :, ::-1]
    tensor = np.empty((1, 3, height, 640), np.float32)
    native.prepare(rgb, tensor)
    if width == 848:
        pad = (height - 362) // 2
        expected = np.full((height, 640, 3), 114, np.uint8)
        expected[pad:pad + 362] = cv2.resize(rgb, (640, 362), interpolation=cv2.INTER_LINEAR)
    else:
        expected = rgb
    assert np.array_equal(tensor[0], expected.transpose(2, 0, 1).astype(np.float32) / 255)
    assert np.array_equal(raw, before)
