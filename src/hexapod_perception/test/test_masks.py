from functools import partial
import json
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CameraInfo, Image

from hexapod_perception import node, trt_engine as trt
from hexapod_perception.node import external_masks, load_model
from hexapod_perception.geometry import _deproject, estimate_relative_pose


def test_untrusted_model_rejected_before_import():
    assert load_model('', False, 'cpu') is None
    with pytest.raises(ValueError):
        load_model('untrusted.pt', False, 'cpu')
    with pytest.raises(ValueError):
        load_model('', True, 'cpu')


def test_invalid_masks_rejected():
    raw = Image(encoding='mono8', width=32, height=32, step=32)
    for value in (0, 3, 4, 16, 255):
        raw.data = bytes([value]) * 1024
        with pytest.raises(ValueError):
            external_masks(raw, raw)


def test_depth_and_mask_geometry():
    bits = np.zeros((100, 100), np.uint8)
    bits[10:90, 5:80] = 1
    bits[2, 2] = 1
    raw = Image(encoding='mono8', width=100, height=100, step=100, data=bits.tobytes())
    masks, scores = external_masks(raw, raw)
    assert not masks['board'][2, 2] and scores['board'] == 1.
    depth = np.full(bits.shape, .6)
    k = np.array([[100., 0, 50], [0, 100., 50], [0, 0, 1.]])
    tf = np.eye(4)
    tf[2, 3] = .15
    pose = estimate_relative_pose(depth, masks['board'], k, tf)
    assert abs(pose.position[2] - .75) < 1e-6
    assert pose.rotation[2, 2] > .999
    assert estimate_relative_pose(depth * 0, masks['board'], k, tf) is None


@pytest.fixture
def metadata():
    return dict(task='segment', names=trt.NAMES, imgsz=[480, 640], batch=1,
                args=dict(batch=1, half=True, int8=False, dynamic=False, nms=False))


def fake_engine(folder, metadata, payload=b'engine'):
    path = folder / 'mock.engine'
    header = json.dumps(metadata).encode()
    path.write_bytes(len(header).to_bytes(4, 'little') + header + payload)
    path.chmod(0o600)
    return path


@pytest.mark.parametrize('field,value', [
    ('task', 'detect'), ('names', {0: 'board'}), ('imgsz', [640, 480]), ('batch', True),
    ('args.batch', 2), ('args.dynamic', True), ('args.nms', True), ('args.half', False),
    ('args.int8', True), ('args', None),
])
def test_engine_reject_metadata_before_import(tmp_path, monkeypatch, metadata, field, value):
    monkeypatch.setattr(trt, 'local_runtime', lambda: pytest.fail('unexpected model import'))
    if field.startswith('args.'):
        metadata['args'][field[5:]] = value
    else:
        metadata[field] = value
    with pytest.raises(ValueError):
        load_model(str(fake_engine(tmp_path, metadata)), True, 'cuda:0')


def test_engine_reject_truncated_and_oversized(tmp_path, metadata):
    path = fake_engine(tmp_path, metadata, b'')
    with pytest.raises(ValueError, match='missing engine payload'):
        trt.check_engine(path)
    for header in [b'', b'1', b'{', b'{"a":1,"a":2}', b' ' * (trt.MAX_METADATA + 1)]:
        path.write_bytes(len(header).to_bytes(4, 'little') + header + b'engine')
        with pytest.raises(ValueError):
            trt.check_engine(path)


def test_engine_requires_local_trust(tmp_path, monkeypatch, metadata):
    monkeypatch.setattr(trt, 'local_runtime', lambda: pytest.fail('unexpected model import'))
    folder = tmp_path / 'private'
    folder.mkdir(mode=0o700)
    path = fake_engine(folder, metadata)
    alias = tmp_path / 'alias'
    alias.symlink_to(folder)
    link = folder / 'link.engine'
    link.symlink_to(path)
    monkeypatch.chdir(folder)
    for candidate, trust, device in [
            (path, False, 'cuda:0'), (path, True, 'cpu'), (path, True, 'cuda:1'),
            (path.name, True, 'cuda:0'), (link, True, 'cuda:0'), (alias / path.name, True, 'cuda:0')]:
        with pytest.raises(ValueError):
            load_model(str(candidate), trust, device)
    for insecure in (path, folder):
        mode = insecure.stat().st_mode
        insecure.chmod(mode | 0o022)
        with pytest.raises(ValueError):
            load_model(str(path), True, 'cuda:0')
        insecure.chmod(mode)
    other = trt.os.getuid() + 1
    monkeypatch.setattr(trt.os, 'getuid', lambda: other)
    with pytest.raises(ValueError):
        load_model(str(path), True, 'cuda:0')


@pytest.mark.parametrize('size', [(480, 640), (384, 640)])
def test_engine_warmup_and_wrong_input(tmp_path, monkeypatch, metadata, size):
    metadata['imgsz'] = list(size)
    source = (480, 848) if size == trt.WIDE_SIZE else (480, 640)
    shapes = {'images': (1, 3, *size), **trt.output_shapes(size)}
    path = fake_engine(tmp_path, metadata)
    backend = SimpleNamespace(engine=True, dynamic=False, names=trt.NAMES.copy(), fp16=False,
                              bindings={n: SimpleNamespace(shape=s) for n, s in shapes.items()})

    class FakeSegmenter:
        def __init__(self, *args, unpad_masks):
            assert unpad_masks
            self.input_sizes = (source, (480, 848))
            assert args == (str(path), node.CLASSES, .15, size, 'cuda:0', 2)
            self.model = SimpleNamespace(predictor=None)

        def __call__(self, rgb):
            assert rgb.shape == (*source, 3) and rgb.dtype == np.uint8 and not rgb.any()
            self.model.predictor = SimpleNamespace(model=backend)

    monkeypatch.setattr(trt, 'local_runtime', lambda: None)
    monkeypatch.setattr(node, 'YoloSegmenter', FakeSegmenter)
    model = load_model(str(path), True, 'cuda:0')
    errors = []
    observer = SimpleNamespace(segmenter=model, invalid=errors.append)
    observer.frame = partial(node.PerceptionNode.frame, observer)
    node.PerceptionNode.consume(observer, Image(width=800, height=480), None, None, None)
    assert errors == ['ENGINE_IMAGE_SIZE_MISMATCH']
    assert trt.check_engine(path, native=True) == b'engine'
    assert trt.check_engine(path, native=True, with_size=True) == (size, b'engine')
    for binding in backend.bindings.values():
        with monkeypatch.context() as patch:
            patch.setattr(binding, 'shape', (0,))
            with pytest.raises(RuntimeError, match='warmup'):
                load_model(str(path), True, 'cuda:0')
    for field, bad in [('engine', False), ('dynamic', True), ('names', {}),
                       ('bindings', {'images': SimpleNamespace(shape=(1, 3, 640, 640))})]:
        with monkeypatch.context() as patch:
            patch.setattr(backend, field, bad)
            with pytest.raises(RuntimeError, match='warmup'):
                load_model(str(path), True, 'cuda:0')


def stamped(ms):
    frame = Image()
    frame.header.stamp.sec, frame.header.stamp.nanosec = divmod(ms * 10**6, 10**9)
    return frame


def test_pair_newest_by_stamp_and_retain_unmatched():
    errors = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10 * 10**9))
    observer = SimpleNamespace(colors=node.Cache(3), depth=node.Cache(3), info=node.Cache(),
                               last_stamp=0, invalid=errors.append, get_clock=lambda: clock)
    for ms in (9790, 9910, 9850):
        observer.colors.add(stamped(ms))
    for ms in (9850, 9910):
        observer.depth.add(stamped(ms))
    assert node.latest_model_pair(observer) is None  # No calibration yet.
    observer.info.add(CameraInfo())
    color, depth, _ = node.latest_model_pair(observer)
    assert node.stamp_ns(color) == node.stamp_ns(depth) == 9910 * 10**6
    assert not observer.colors.frames
    observer.last_stamp = node.stamp_ns(color)
    observer.colors.add(stamped(9990))
    observer.colors.add(stamped(9940))
    assert node.stamp_ns(node.latest_model_pair(observer)[0]) == 9940 * 10**6
    assert node.latest_model_pair(observer) is None
    observer.depth.add(stamped(9990))
    color, depth, _ = node.latest_model_pair(observer)
    assert node.stamp_ns(color) == node.stamp_ns(depth) == 9990 * 10**6
    assert not errors
    observer.last_stamp = node.stamp_ns(color)
    for ms in (9990, 9980, 10100):
        observer.colors.add(stamped(ms))
    assert node.latest_model_pair(observer) is None
    assert not observer.colors.frames
    assert errors == ['STALE_OR_OUT_OF_ORDER_RGB'] * 3
    observer.last_stamp = 0
    observer.colors.add(stamped(9749))
    assert node.latest_model_pair(observer) is None
    assert not observer.colors.frames and len(errors) == 4


def test_original_pt_and_external_masks(tmp_path, monkeypatch):
    checkpoint = tmp_path / 'trusted.pt'
    checkpoint.write_bytes(b'placeholder')
    monkeypatch.setattr(node, 'offline', lambda: None)
    monkeypatch.setattr(node, 'YoloSegmenter', lambda *args: args)
    assert load_model(str(checkpoint), True, 'cpu') == (
        str(checkpoint), node.CLASSES, .15, 640, 'cpu', 2)
    calls, errors = [], []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10 * 10**9))
    observer = SimpleNamespace(colors=node.Cache(), depth=node.Cache(), info=node.Cache(),
                               masks=node.Cache(), last_stamp=0, invalid=errors.append,
                               get_clock=lambda: clock, segmenter=None,
                               last_update=node.time.monotonic(), consume=lambda *x: calls.append(x))
    observer.info.add(CameraInfo())
    for ms in (9900, 9970):
        observer.colors.add(stamped(ms))
        observer.depth.add(stamped(ms))
    observer.masks.add(stamped(9901))
    observer.masks.add(stamped(9970))
    node.PerceptionNode.process(observer)
    assert not calls and not errors
    observer.masks.add(stamped(9900))
    node.PerceptionNode.process(observer)
    assert len(calls) == 1
    assert node.stamp_ns(calls[0][0]) == node.stamp_ns(calls[0][-1]) == 9900 * 10**6
    observer.segmenter = object()
    observer.last_update -= 1.
    observer.colors.frames.clear()
    node.PerceptionNode.process(observer)
    assert errors == ['RGBD_OR_MASK_TIMEOUT']


def segmenter_with_masks(monkeypatch, raw, **options):
    def tensor(array):
        return SimpleNamespace(cpu=lambda: SimpleNamespace(numpy=lambda: array))

    prediction = SimpleNamespace(names=trt.NAMES, masks=SimpleNamespace(data=tensor(raw)),
                                 boxes=SimpleNamespace(cls=tensor(np.array([2, 3])),
                                                       conf=tensor(np.array([.8, .9]))))
    model = SimpleNamespace(predict=lambda *args, **kwargs: [prediction])
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=lambda *a, **kw: model))
    return node.YoloSegmenter('fake', node.CLASSES, erosion_pixels=0, **options)


@pytest.mark.parametrize('width', [640, 848])
def test_letterbox_rectangles_and_impulses(monkeypatch, width):
    raw = np.zeros((2, 480, 640), np.float32)
    raw[0, 59:240, 160:480] = 1
    raw[1, 240, 320] = 1
    raw[1, 58, 0] = raw[1, 421, 0] = 1  # Last and first rows of padding at 848.
    segment = segmenter_with_masks(monkeypatch, raw, unpad_masks=True)
    masks, _ = segment(np.zeros((480, width, 3), np.uint8))
    rectangle = np.zeros((480, width), bool)
    rectangle[0 if width == 848 else 59:240, width // 4:width * 3 // 4] = True
    assert np.array_equal(masks['front_feature'], rectangle)
    pulses = np.zeros_like(rectangle)
    if width == 848:
        pulses[240:242, 424:426] = True
    else:
        pulses[240, 320] = pulses[58, 0] = pulses[421, 0] = True
    assert np.array_equal(masks['top_green_feature'], pulses)


def test_static_model_rejects_other_inputs_and_mask_geometry(monkeypatch):
    raw = np.ones((2, 320, 640), np.float32)
    segment = segmenter_with_masks(monkeypatch, raw, unpad_masks=True)
    with pytest.raises(ValueError, match='ENGINE_IMAGE_SIZE_MISMATCH'):
        segment(np.zeros((640, 480, 3), np.uint8))
    with pytest.raises(ValueError, match='ENGINE_MASK_SIZE_MISMATCH'):
        segment(np.zeros((480, 848, 3), np.uint8))
    default = segmenter_with_masks(monkeypatch, raw)
    masks, _ = default(np.zeros((640, 480, 3), np.uint8))
    assert masks['front_feature'].shape == (640, 480) and masks['front_feature'].all()


def full_deprojection(depth, mask, k, transform, stride):
    depth = np.asarray(depth, np.float64)
    sampled = np.zeros(depth.shape, bool)
    sampled[::stride, ::stride] = True
    valid = np.asarray(mask, bool) & sampled & np.isfinite(depth)
    valid &= (depth >= .15) & (depth <= 8.)
    v, u = np.nonzero(valid)
    z = depth[v, u]
    camera = np.column_stack(((u - k[0, 2]) * z / k[0, 0],
                              (v - k[1, 2]) * z / k[1, 1], z))
    return camera @ transform[:3, :3].T + transform[:3, 3]


@pytest.mark.parametrize("shape", [(1, 1), (19, 32), (32, 25), (81, 117), (480, 848)])
@pytest.mark.parametrize("dtype", [np.float64, np.float32, np.uint16])
def test_sparse_deprojection_matches_full_grid(shape, dtype):
    rng = np.random.default_rng(919)
    depth = rng.uniform(-1, 10, size=shape).astype(dtype)
    if dtype != np.uint16:
        values = [np.nan, -np.inf, np.inf, 0., np.nextafter(.15, 0.), .15,
                  np.nextafter(.15, 1.), np.nextafter(8., 0.), 8., np.nextafter(8., 9.)]
        depth.flat[:len(values)] = values[:depth.size]
    mask = rng.random(shape) > .72
    mask[0] = True
    mask[-1, -1] = True
    k = np.array([[531.289, 0., 31.37], [0., 599.2, 26.41], [0., 0., 1.]])
    transform = np.array([[.6, 0., .8, .01], [0., 1., 0., -.5], [-.8, 0., .6, 1.8], [0., 0., 0., 1.]])
    for stride in (-493, -7, -3, -2, -1, 1, 2, 3, 11, 922):
        expected = full_deprojection(depth, mask, k, transform, stride)
        actual = _deproject(depth, mask, k, transform, stride)
        assert actual.dtype == np.float64
        np.testing.assert_array_equal(actual, expected)
    assert _deproject(depth, np.zeros_like(mask), k, transform).shape == (0, 3)
    with pytest.raises(ValueError):
        _deproject(depth, mask, k, transform, 0)


def full_component(mask):
    n, labels, stats, _ = cv2.connectedComponentsWithStats(np.asarray(mask, np.uint8), connectivity=8)
    if n == 1:
        return np.asarray(mask, bool)
    return labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))


def mask_samples():
    mask = np.zeros((43, 68), bool)
    yield mask.copy()
    yield ~mask
    mask[7, 5] = True
    yield mask.copy()
    mask[7:13, 5:11] = True
    mask[6:12, 22:28] = True
    yield mask.copy()  # Tied components with odd ROI origin.
    mask[15:38, 4:13] = True
    yield mask.copy()
    mask[0, -1] = mask[-1, 0] = True
    yield mask.copy()
    for x in range(4, 10):
        thin = np.zeros((63, 83), bool)
        thin[8:54, x] = True
        thin[5, x] = True
        yield thin
        yield thin.T
    rng = np.random.default_rng(563)
    for shape in [(31, 40), (1, 31), (17, 1), (61, 59), (480, 848)]:
        for density in (.001, .15, .9):
            data = rng.random(shape) < density
            yield data[::-1, ::-1]
            yield np.pad(data, ((8, 8), (8, 8)))


def test_cropped_components_and_features_exactly_match_full_images():
    for mask in mask_samples():
        actual = node._largest_connected_component(mask)
        assert actual.dtype == bool and actual.shape == mask.shape
        np.testing.assert_array_equal(actual, full_component(mask))
        center, scale = node._mask_center_scale(mask)
        ys, xs = np.nonzero(mask)
        if not len(xs):
            assert center is None and scale == 0.
            assert not node._mask_is_complete(mask, 1.)
            assert not node._feature_near_mask([((0, 0), 1.)], mask)
            continue
        np.testing.assert_array_equal(center, np.array([np.mean(xs), np.mean(ys)]))
        assert scale == max(xs.max() - xs.min() + 1, ys.max() - ys.min() + 1)
        for margin in (0, 8):
            for minimum in (len(xs), len(xs) + 1, 500):
                expected = (len(xs) >= minimum and xs.min() >= margin and ys.min() >= margin
                            and xs.max() < mask.shape[1] - margin and ys.max() < mask.shape[0] - margin)
                assert node._mask_is_complete(mask, .5, .5, minimum, margin) == expected
                assert not node._mask_is_complete(mask, .4999, .5, minimum, margin)
        dx = .25 * scale
        detections = [((xs.min() - dx, ys.min() - dx), 1.),
                      ((xs.max() + dx, ys.max() + dx), .8),
                      ((xs.min() - dx - .001, ys.min()), .9),
                      ((xs.max(), ys.max() + dx + .001), .9)]
        assert node._feature_near_mask(detections, mask) == detections[:2]


def test_skip_empty_feature_scan_and_same_size_resize(monkeypatch):
    def unexpected(*args, **kwargs):
        pytest.fail('unexpected full-image processing')

    monkeypatch.setattr(node, '_mask_bounds', unexpected)
    assert node._feature_near_mask([], None) == []
    monkeypatch.setattr(cv2, 'resize', unexpected)
    raw = np.zeros((2, 480, 640), np.float32)
    raw[0, 47, 311] = .6
    segment = segmenter_with_masks(monkeypatch, raw)
    masks, _ = segment(np.zeros((480, 640, 3), np.uint8))
    np.testing.assert_array_equal(masks['front_feature'], raw[0] > .5)


@pytest.mark.parametrize('device, trusted, path', [
    ('cuda:0', False, '/private/a.engine'), ('cuda:0', True, ''),
    ('cuda:0', True, 'relative.engine'), ('cpu', True, '/private/a.engine'),
    ('cuda:0', True, '/private/a.pt'), ('cuda:1', True, '/private/a.engine')])
def test_explicit_native_backend_requires_trusted_engine(device, trusted, path):
    with pytest.raises(ValueError):
        load_model(path, trusted, device, 'tensorrt_native')


def test_native_engine_privacy_and_metadata(tmp_path, metadata):
    with pytest.raises(ValueError, match='segmentation_backend'):
        load_model('', False, 'cpu', 'unknown')
    engine = fake_engine(tmp_path, metadata)
    assert trt.check_engine(engine, native=True) == b'engine'
    for path, mode in [(engine, 0o640), (tmp_path, 0o750)]:
        before = path.stat().st_mode
        path.chmod(mode)
        trt.check_engine(engine)  # Original adapter still accepts read-only sharing.
        with pytest.raises(ValueError, match='0700'):
            trt.check_engine(engine, native=True)
        path.chmod(before)
    link = tmp_path / 'link.engine'
    link.symlink_to(engine)
    with pytest.raises(ValueError):
        trt.check_engine(link, native=True)
    metadata['args']['nms'] = True
    with pytest.raises(ValueError, match='metadata'):
        trt.check_engine(fake_engine(tmp_path, metadata), native=True)


def test_payload_from_same_descriptor(monkeypatch, tmp_path, metadata):
    engine = fake_engine(tmp_path, metadata, b'original')
    validate = trt._check_metadata

    def replace_path(data):
        validate(data)
        engine.rename(tmp_path / 'moved.engine')
        fake_engine(tmp_path, metadata, b'replaced')

    monkeypatch.setattr(trt, '_check_metadata', replace_path)
    assert trt.check_engine(engine, native=True) == b'original'


@pytest.mark.parametrize('dtype', [np.uint8, np.float32, np.float64, np.bool_, np.int16])
def test_instance_mask_threshold_and_independent_output(dtype):
    from hexapod_perception.segmenter import _combine_instances

    if dtype == np.uint8:
        raw = np.arange(256, dtype=dtype).reshape(16, 16)
    elif dtype in (np.float32, np.float64):
        raw = np.array([[-1., 0., np.nextafter(dtype(.5), dtype(0.)), .5,
                         np.nextafter(dtype(.5), dtype(1.)), 1.]], dtype=dtype)
    elif dtype == np.bool_:
        raw = np.array([[False, True, False]], dtype=dtype)
    else:
        raw = np.array([[-32768, -1, 0, 1, 255]], dtype=dtype)
    before = raw.copy()
    masks, _ = _combine_instances(node.CLASSES, raw.shape, trt.NAMES, [(raw, 2, .9)], 0, False)
    result = masks['front_feature']
    assert result.dtype == np.bool_ and not np.shares_memory(result, raw)
    np.testing.assert_array_equal(result, before > .5)
    result[:] = False
    np.testing.assert_array_equal(raw, before)


def test_uint8_nearest_after_unpadding_is_independent():
    from hexapod_perception.segmenter import _combine_instances

    raw = np.full((480, 640), 255, dtype=np.uint8)
    raw[59:421] = 0
    raw[160:320, 192:448] = np.arange(256, dtype=np.uint8)
    before = raw.copy()
    expected = cv2.resize(before[59:421], (848, 480), interpolation=cv2.INTER_NEAREST) > .5
    masks, _ = _combine_instances(node.CLASSES, (480, 848), trt.NAMES, [(raw, 2, .9)], 0, True)
    np.testing.assert_array_equal(masks['front_feature'], expected)
    masks['front_feature'][:] = True
    np.testing.assert_array_equal(raw, before)


@pytest.mark.parametrize('size', [[384., 640], [384, 640.], [384, 641], [416, 640], [640, 384]])
def test_unrecognized_wide_metadata(tmp_path, metadata, size):
    metadata['imgsz'] = size
    with pytest.raises(ValueError, match='metadata'):
        trt.check_engine(fake_engine(tmp_path, metadata), native=True, with_size=True)


@pytest.mark.parametrize('height,pad', [(480, 59), (384, 11)])
def test_static_engine_restores_wide_masks(monkeypatch, height, pad):
    raw = np.zeros((2, height, 640), np.uint8)
    raw[0, pad-1, :] = raw[0, height-pad, :] = 1
    raw[0, pad:pad+4, 85:301] = raw[0, height-pad-4:height-pad, 100:320] = 1
    raw[1, pad+181, 320] = 1
    segment = segmenter_with_masks(monkeypatch, raw, image_size=(height, 640), unpad_masks=True)
    rgb = np.zeros((480, 848, 3), np.uint8)
    masks, _ = segment(rgb)
    for channel, name in enumerate(('front_feature', 'top_green_feature')):
        expected = cv2.resize(raw[channel, pad:pad+362], (848, 480), interpolation=cv2.INTER_NEAREST)
        np.testing.assert_array_equal(masks[name], expected.astype(bool))
    if height == 384:
        with pytest.raises(ValueError, match='ENGINE_IMAGE_SIZE_MISMATCH'):
            segment(np.zeros((480, 640, 3), np.uint8))
    wrong = segmenter_with_masks(monkeypatch, raw, image_size=(864-height, 640), unpad_masks=True)
    with pytest.raises(ValueError, match='ENGINE_MASK_SIZE_MISMATCH'):
        wrong(rgb)


@pytest.fixture
def model_frame(monkeypatch):
    statuses = []
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10 * 10**9))
    masks = {key: np.zeros((100, 160), bool) for key in node.CLASSES}
    scores = dict.fromkeys(masks, 0.)
    probe = SimpleNamespace(
        _native=False,
        status_pub=SimpleNamespace(publish=lambda msg: statuses.append(json.loads(msg.data))),
        output_frame='camera', buffer=None, get_clock=lambda: clock, segmenter=lambda _: (masks, scores),
        board_class='board', xiaolan_class='platform_robot', depth_stride=3,
        _detect_tags=node.AprilTag().detect, direction_jump_degrees=60.,
        maximum_rmse=.035, minimum_normal_z=.10, xiaolan_complete_confidence=.5,
        xiaolan_complete_minimum_pixels=500, xiaolan_complete_border_margin=8,
        front_feature_confidence=.15, green_feature_confidence=.15, front_hold_seconds=.5,
        colors=node.Cache(), depth=node.Cache(), info=node.Cache(),
        board_pub=[], board_position_pub=[], xiaolan_pub=[], xiaolan_position_pub=[],
        _publish_pose=lambda pub, pose, stamp: pub.append(pose),
        _publish_position=lambda pub, position, stamp: pub.append(position))
    for name in ('reset_heading', 'invalid', 'frame', 'consume', 'process', '_accept_direction'):
        setattr(probe, name, partial(getattr(node.PerceptionNode, name), probe))
    probe.reset_heading()
    monkeypatch.setattr(node, 'lookup', lambda *args: np.eye(4))
    info = CameraInfo(width=160, height=100, k=[100., 0., 80., 0., 100., 50., 0., 0., 1.])
    color = Image(width=160, height=100, encoding='rgb8', step=480, data=bytes(48000))
    depth = Image(width=160, height=100, encoding='16UC1', step=320,
                  data=np.full((100, 160), 440, '<u2').tobytes())
    info.header.frame_id = color.header.frame_id = depth.header.frame_id = 'camera'
    color.header.stamp = depth.header.stamp = stamped(9900).header.stamp
    return probe, color, depth, info, statuses, masks, scores


@pytest.mark.parametrize('native', [True, False])
def test_inference_ms_is_scoped_to_fresh_native_results(model_frame, native):
    probe, color, depth, info, statuses, masks, scores = model_frame
    probe._native = native
    elapsed = iter((12.345, 0., 23.5))

    def segment(rgb):
        segment.inference_ms = next(elapsed)
        if segment.inference_ms == 23.5:
            probe.get_clock().now = lambda: SimpleNamespace(nanoseconds=11 * 10**9)
        return masks, scores

    probe.segmenter = segment
    masks['board'][15:80, 10:68] = True
    scores['board'] = .9
    probe.consume(color, depth, info, None)
    assert statuses[-1]['board_valid']
    masks['board'].fill(False)
    color.header.stamp = depth.header.stamp = stamped(9940).header.stamp
    probe.consume(color, depth, info, None)
    assert statuses[-1]['reason'] == 'NO_SEGMENT'
    if native:
        assert [s['inference_ms'] for s in statuses] == [12.345, 0.]
    else:
        assert all('inference_ms' not in s for s in statuses)

    probe.last_update -= .251
    probe.process()
    depth.step += 2
    probe.consume(color, depth, info, None)
    depth.step -= 2
    color.header.stamp = depth.header.stamp = stamped(9980).header.stamp
    probe.consume(color, depth, info, None)
    assert [s['reason'] for s in statuses[2:]] == [
        'RGBD_OR_MASK_TIMEOUT', 'INVALID_IMAGE_LAYOUT', 'STALE_RGBD_RESULT']
    assert all('inference_ms' not in s for s in statuses[2:])


def test_consumed_empty_frames_have_current_color_stamp_only(model_frame):
    probe, color, depth, info, statuses, _, _ = model_frame
    invalid = dict(frame='camera', board_valid=False, board_position_valid=False,
                   xiaolan_valid=False, xiaolan_position_valid=False, xiaolan_yaw_valid=False)
    for ms in (9850, 9920):
        probe._last_front_stamp = 42
        probe._pending_rotation_count = 2
        color.header.stamp = stamped(ms).header.stamp
        depth.header.stamp = stamped(ms + 5).header.stamp
        probe.consume(color, depth, info, None)
        assert statuses[-1] == dict(invalid, reason='NO_SEGMENT', source_stamp_ns=ms * 10**6)
        assert probe._last_front_stamp is None and probe._pending_rotation_count == 0
    probe.last_update -= .251
    probe.process()
    assert statuses[-1] == dict(invalid, reason='RGBD_OR_MASK_TIMEOUT')
    probe.colors.add(stamped(9910))
    probe.process()
    assert statuses[-1] == dict(invalid, reason='STALE_OR_OUT_OF_ORDER_RGB')
    color.header.stamp = stamped(9980).header.stamp
    depth.header.stamp = stamped(9300).header.stamp
    probe.consume(color, depth, info, None)
    assert statuses[-1] == dict(invalid, reason='STALE_OR_UNALIGNED_DEPTH')
    assert len(statuses) == 5


@pytest.mark.parametrize('rejected', [.15, np.nextafter(.5, 0.), -1., 1.01, np.nan, np.inf, -np.inf, None])
def test_body_rejection_clears_heading_and_preserves_board(model_frame, monkeypatch, rejected):
    probe, color, depth, info, statuses, masks, scores = model_frame
    body, board = masks['platform_robot'], masks['board']
    body[25:75, 80:150] = True
    masks['front_feature'][45:55, 135:145] = True
    scores.update(platform_robot=.9, front_feature=.9)
    probe.consume(color, depth, info, None)
    assert statuses[-1]['xiaolan_valid'] and probe._last_front_stamp == 9900 * 10**6
    assert len(probe.xiaolan_pub) == len(probe.xiaolan_position_pub) == 1
    probe._pending_rotation, probe._pending_rotation_count = np.eye(3), 2
    if rejected is None:
        body.fill(False)  # Board only.
    else:
        scores['platform_robot'] = rejected
    board[15:80, 10:68] = True
    scores['board'] = .8
    pose = node.estimate_relative_pose

    def board_only(z, mask, *args, **kwargs):
        assert mask is board
        return pose(z, mask, *args, **kwargs)

    monkeypatch.setattr(node, 'estimate_relative_pose', board_only)
    monkeypatch.setattr(node, 'estimate_relative_position', lambda *a, **k: pytest.fail('fallback'))
    color.header.stamp = depth.header.stamp = stamped(9970).header.stamp
    probe.consume(color, depth, info, None)
    status = statuses[-1]
    assert status['board_position_valid'] and status['board_valid']
    assert len(probe.board_pub) == len(probe.board_position_pub) == 1
    assert len(probe.xiaolan_pub) == len(probe.xiaolan_position_pub) == 1
    assert probe._last_front_stamp is probe._last_front_rotation is probe._pending_rotation is None
    assert not probe._pending_rotation_count
    assert not any(status[key] for key in ('xiaolan_valid', 'xiaolan_complete', 'xiaolan_yaw_valid',
                                           'xiaolan_yaw_held', 'xiaolan_position_valid'))
    assert status['source_stamp_ns'] == 9970 * 10**6 and 'reason' not in status
    assert status['xiaolan_direction_source'] == 'none'
    if rejected is None:
        assert 'xiaolan_position_reason' not in status
    else:
        assert status['xiaolan_score'] == (rejected if np.isfinite(rejected) else None)
        reason = 'LOW_CONFIDENCE' if 0. <= rejected < .5 else 'INVALID_CONFIDENCE'
        assert status['xiaolan_position_reason'] == reason


@pytest.mark.parametrize('score,cropped', [(.5, False), (1., True)])
def test_credible_body_keeps_independent_xyz(model_frame, score, cropped):
    probe, color, depth, info, statuses, masks, scores = model_frame
    scores['platform_robot'] = score
    if cropped:
        # Nine sampled points support the independent position fallback only.
        masks['platform_robot'][25:34, 151:160] = True
    else:
        masks['platform_robot'][25:75, 80:150] = True
    probe.consume(color, depth, info, None)
    status = statuses[-1]
    assert status['xiaolan_complete'] == (not cropped)
    assert status['xiaolan_position_valid'] and not status['xiaolan_valid']
    assert probe.xiaolan_position_pub[0][2] == pytest.approx(.44)
    assert not probe.xiaolan_pub and 'xiaolan_position_reason' not in status


@pytest.mark.parametrize('weak', [True, False])
def test_empty_or_weak_skips_depth_work_but_checks_layout_and_result_age(
        model_frame, monkeypatch, weak):
    probe, color, depth, info, statuses, masks, scores = model_frame
    if weak:
        masks['platform_robot'][20:60, 80:150] = True
        scores['platform_robot'] = .2

    def unexpected(*args, **kwargs):
        pytest.fail('unexpected depth conversion or fit')

    pixels = node.pixels

    def checked(msg):
        array = pixels(msg)
        return SimpleNamespace(astype=unexpected) if msg is depth else array

    probe._detect_tags = unexpected
    monkeypatch.setattr(node, 'pixels', checked)
    monkeypatch.setattr(node, 'estimate_relative_pose', unexpected)
    monkeypatch.setattr(node, 'estimate_relative_position', unexpected)
    probe.consume(color, depth, info, None)
    assert not statuses[-1]['xiaolan_position_valid']
    if weak:
        assert statuses[-1]['xiaolan_position_reason'] == 'LOW_CONFIDENCE'
    else:
        assert statuses[-1]['reason'] == 'NO_SEGMENT'
    depth.step += 2
    probe.consume(color, depth, info, None)
    assert statuses[-1]['reason'] == 'INVALID_IMAGE_LAYOUT'
    depth.step -= 2

    def delayed(_):
        probe.get_clock().now = lambda: SimpleNamespace(nanoseconds=11 * 10**9)
        return masks, scores

    probe.segmenter = delayed
    probe.consume(color, depth, info, None)
    assert statuses[-1]['reason'] == 'STALE_RGBD_RESULT'
    assert 'source_stamp_ns' not in statuses[-1]


def marker(side=56, tag_id=255):
    dictionary = node.AprilTag().dictionary
    generate = (cv2.aruco.generateImageMarker if hasattr(cv2.aruco, 'generateImageMarker')
                else cv2.aruco.drawMarker)
    return generate(dictionary, tag_id, side)[:, :, None]


@pytest.mark.parametrize('reject_body', [True, False])
def test_decoded_tag_rejects_only_covered_class(model_frame, reject_body):
    probe, color, depth, info, statuses, masks, scores = model_frame
    rgb = node.pixels(color)
    rgb.fill(255)
    masks['board'][26:74, 16:64] = True
    masks['platform_robot'][26:74, 96:144] = True
    masks['front_feature'][46:54, 134:142] = True
    scores.update(platform_robot=.95, board=.86, front_feature=.8)
    probe.consume(color, depth, info, None)
    assert statuses[-1]['board_valid'] and statuses[-1]['xiaolan_valid']
    assert probe._last_front_stamp is not None
    probe._pending_rotation, probe._pending_rotation_count = np.eye(3), 2
    left = 92 if reject_body else 12
    rgb[22:78, left:left+56] = marker()
    detect, calls = probe._detect_tags, []

    def counted(gray):
        calls.append(gray.shape)
        return detect(gray)

    probe._detect_tags = counted
    color.header.stamp = depth.header.stamp = stamped(9970).header.stamp
    probe.consume(color, depth, info, None)
    status = statuses[-1]
    assert calls == [(100, 160)]
    assert 'reason' not in status and status['source_stamp_ns'] == 9970 * 10**6
    assert status['board_score'] == .86 and status['xiaolan_score'] == .95
    assert status['board_valid'] == status['board_position_valid'] == reject_body
    assert status['xiaolan_valid'] == status['xiaolan_position_valid'] == (not reject_body)
    assert len(probe.board_pub) == len(probe.board_position_pub) == 1 + reject_body
    assert len(probe.xiaolan_pub) == len(probe.xiaolan_position_pub) == 2 - reject_body
    if reject_body:
        assert status['xiaolan_position_reason'] == 'TAG_DOMINATED'
        assert 'board_position_reason' not in status
        assert not any(status[k] for k in ('xiaolan_yaw_valid', 'xiaolan_yaw_held', 'xiaolan_complete'))
        assert probe._last_front_stamp is probe._last_front_rotation is probe._pending_rotation is None
        assert not probe._pending_rotation_count
    else:
        assert status['board_position_reason'] == 'TAG_DOMINATED'
        assert 'xiaolan_position_reason' not in status


def test_tag_with_weak_body_preserves_low_confidence_and_external_masks(model_frame):
    probe, color, depth, info, statuses, masks, scores = model_frame
    rgb = node.pixels(color)
    rgb.fill(255)
    rgb[22:78, 52:108] = marker()
    masks['board'][24:76, 54:80] = True
    masks['platform_robot'][24:76, 80:106] = True
    scores.update(platform_robot=.19, board=.85)
    probe.consume(color, depth, info, None)
    status = statuses[-1]
    assert status['board_position_reason'] == 'TAG_DOMINATED'
    assert status['xiaolan_position_reason'] == 'LOW_CONFIDENCE'
    assert not status['board_position_valid'] and not status['xiaolan_position_valid']
    assert not probe.xiaolan_position_pub and not probe.board_position_pub

    probe.segmenter = None
    probe._detect_tags = lambda _: pytest.fail('external masks must not run tag detection')
    bits = masks['board'].astype(np.uint8) | (masks['platform_robot'].astype(np.uint8) << 1)
    external = Image(header=color.header, width=160, height=100, encoding='mono8',
                     step=160, data=bits.tobytes())
    probe.consume(color, depth, info, external)
    status = statuses[-1]
    assert status['board_position_valid'] and status['xiaolan_position_valid']
    assert 'inference_ms' not in status
    assert not any(k.endswith('_position_reason') for k in status)


def test_decoded_union_and_exact_two_thirds_threshold():
    rgb = np.full((480, 848, 3), 255, np.uint8)
    rgb[84:212, 100:228] = marker(128, 17)
    rgb[228:356, 500:628] = marker(128, 255)
    covered = node._tag_coverage(rgb, node.AprilTag().detect)
    assert covered.shape == rgb.shape[:2] and covered[150, 140] and covered[300, 550]
    mask = np.zeros_like(covered, bool)
    mask[150, 140] = mask[300, 550] = mask[100, 400] = True
    assert node._tag_dominated(mask, covered)  # 2/3, across different tags.
    mask[100, 401] = True
    assert not node._tag_dominated(mask, covered)
    rgb[:, :160] = 255
    rgb[:, 560:] = 255
    assert node._tag_coverage(rgb, node.AprilTag().detect) is None


@pytest.mark.parametrize('shape', [(481, 848), (848, 481)])
def test_tag_center_mapping_after_rounded_resize(shape):
    rgb = np.zeros((*shape, 3), np.uint8)
    quad = np.array([[[20.2, 30.2], [100.2, 30.2], [100.2, 170.2], [20.2, 170.2]]], np.float32)

    def detect(gray):
        assert gray.shape == tuple(round(n * .5) for n in shape)
        return [quad], np.array([[255]]), []

    covered = node._tag_coverage(rgb, detect)
    # The short side is 481/240 per output pixel, the long side exactly 2.
    expected = np.zeros(shape, np.uint8)
    if shape[0] == 481:
        expected[61:343, 41:202] = 1
    else:
        expected[61:342, 41:202] = 1
    np.testing.assert_array_equal(covered, expected)
