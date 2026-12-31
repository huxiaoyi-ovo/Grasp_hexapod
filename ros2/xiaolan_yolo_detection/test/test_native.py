"""No device access. Stand in for both optional vendor bindings and trtexec."""
import ctypes
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from xiaolan_ros import native


class Handle:
    def __int__(self):
        return 123


class FakeCuda:
    cudaError_t = SimpleNamespace(cudaSuccess=0)
    cudaStreamCaptureMode = SimpleNamespace(cudaStreamCaptureModeThreadLocal=9)
    cudaMemcpyKind = SimpleNamespace(cudaMemcpyHostToDevice=1, cudaMemcpyDeviceToHost=2)

    def __init__(self):
        self.buffers = {}
        self.events = []
        self.fail = None
        self.sent = []
        self.sizes = {101: 3 * 416 * 416 * 4, 102: 5 * 3549 * 4}
        self.graph = self.instance = None
        self.capturing = False

    def cudaSetDevice(self, index):
        assert index == 0
        return (0,)

    def cudaGetDeviceProperties(self, index):
        assert index == 0
        return 0, SimpleNamespace(major=8, minor=7)

    def cudaStreamCreate(self):
        self.events.append('stream')
        return 0, 12

    def cudaMalloc(self, size):
        if self.fail == 'allocate' and self.buffers:
            return 2, None
        self.events.append('alloc')
        ptr = 101 + len(self.buffers)
        self.buffers[ptr] = size
        return 0, ptr

    def cudaStreamBeginCapture(self, stream, mode):
        assert stream == 12 and mode == 9 and self.events[-1] == 'sync'
        assert not self.capturing and 'begin' not in self.events
        self.events.append('begin')
        self.capturing = self.fail != 'begin'
        return (int(not self.capturing),)

    def cudaStreamEndCapture(self, stream):
        assert stream == 12 and self.capturing
        self.events.append('end')
        self.capturing = False
        if self.fail == 'end':
            return 1, None
        if self.fail == 'null_graph':
            return 0, 0
        self.graph = Handle()
        return 0, self.graph

    def cudaGraphInstantiate(self, graph, flags):
        assert self.graph is graph and flags == 0 and not self.capturing
        self.events.append('instantiate')
        if self.fail == 'instantiate':
            return 1, None
        if self.fail == 'null_instance':
            return 0, 0
        self.instance = Handle()
        return 0, self.instance

    def cudaGraphDestroy(self, graph):
        assert graph is self.graph and graph is not None
        self.events.append('release_graph')
        self.graph = None
        return (int(self.fail == 'release_graph'),)

    def cudaGraphLaunch(self, instance, stream):
        assert instance is self.instance and instance is not None
        assert self.graph is None and stream == 12 and self.events[-1] == 'upload'
        self.events.append('launch')
        return (int(self.fail == 'launch'),)

    def cudaGraphExecDestroy(self, instance):
        assert instance is self.instance and instance is not None
        assert self.events[-1] == 'sync'
        self.instance = None
        self.events.append('release_instance')
        return (int(self.fail == 'release_instance'),)

    def cudaMemcpyAsync(self, dst, src, size, direction, stream):
        assert stream == 12 and not self.capturing
        if direction == 1:
            assert dst == 101 and size == self.buffers[dst] == self.sizes[dst]
            self.sent.append(src)
            self.events.append('upload')
        else:
            assert direction == 2 and src in (102, 103) and size == self.buffers[src] == self.sizes[src]
            if src == 102:
                assert self.events[-1] == ('launch' if self.instance else 'execute')
            else:
                assert self.events[-1] == 'download'
            self.events.append('download')
            invalid = self.fail == 'nan' or (self.instance and self.fail == 'replay_nan')
            ctypes.memset(dst, 255 if invalid else 0, size)
            if self.instance and self.fail == 'mismatch':
                ctypes.c_float.from_address(dst).value = 1.
            if src == 103:
                if self.fail == 'copy_second':
                    return (1,)
                ctypes.c_float.from_address(dst).value = (float('nan') if self.fail == 'nan_second'
                    else 3. if self.instance and self.fail == 'mismatch_second' else 2.)
        failed = self.fail == 'copy' or (self.instance and self.fail == self.events[-1])
        return (int(bool(failed)),)

    def cudaStreamSynchronize(self, stream):
        assert stream == 12 and not self.capturing
        self.events.append('sync')
        return (int(self.fail == 'sync' or (self.instance is not None and self.fail == 'replay_sync')),)

    def cudaFree(self, ptr):
        assert 'sync' in self.events and self.instance is None
        self.buffers.pop(ptr)
        self.events.append('free')
        return (int(self.fail == 'free' and ptr == 102),)

    def cudaStreamDestroy(self, stream):
        assert stream == 12 and not self.buffers
        self.events.append('destroy')
        return (0,)


class FakeEngine:
    num_io_tensors = 2
    num_optimization_profiles = 1

    def __init__(self, cu):
        self.cu = cu
        self.bound = {}
        self.names = ('images', 'output0')
        self.modes = dict(images='input', output0='output')
        self.shapes = dict(images=native.INPUT, output0=native.OUTPUT)
        self.location, self.dtype, self.format = 'gpu', 'float32', 'linear'

    def get_tensor_name(self, index):
        return self.names[index]

    def get_tensor_mode(self, name):
        return self.modes[name]

    def get_tensor_shape(self, name):
        return self.shapes[name]

    def get_tensor_location(self, _):
        return self.location

    def get_tensor_dtype(self, _):
        return self.dtype

    def get_tensor_format(self, _):
        return self.format

    def create_execution_context(self):
        self.cu.events.append('context')
        return None if self.cu.fail == 'context' else self

    def set_tensor_address(self, name, ptr):
        assert name not in self.bound
        self.bound[name] = ptr
        return not ((self.cu.fail == 'bind' and name == 'output0')
                    or (self.cu.fail == 'bind_second' and name == 'output1'))

    def execute_async_v3(self, stream_handle):
        expected = dict(images=101, output0=102)
        if self.num_io_tensors == 3:
            expected['output1'] = 103
        assert stream_handle == 12 and self.bound == expected
        if self.cu.capturing:
            assert self.cu.events[-1] == 'begin'
            self.cu.events.append('capture')
            if self.cu.fail == 'capture_exception':
                raise RuntimeError('capture enqueue exception')
            return self.cu.fail != 'capture_false'
        assert self.cu.events[-1] == 'upload' and self.cu.instance is None
        self.cu.events.append('execute')
        return self.cu.fail != 'execute'


@pytest.fixture(autouse=True)
def platform(monkeypatch):
    cu = FakeCuda()
    engine = FakeEngine(cu)

    class Logger:
        WARNING = 2

        def __init__(self, level):
            assert level == self.WARNING

    def deserialize(data):
        assert data == b'local-plan'
        return None if cu.fail == 'deserialize' else engine

    trt = SimpleNamespace(
        __version__='10.3.0', float32='float32', Logger=Logger,
        Runtime=lambda _: SimpleNamespace(deserialize_cuda_engine=deserialize),
        TensorIOMode=SimpleNamespace(INPUT='input', OUTPUT='output'),
        TensorFormat=SimpleNamespace(LINEAR='linear'), TensorLocation=SimpleNamespace(DEVICE='gpu'))
    monkeypatch.setitem(sys.modules, 'tensorrt', trt)
    monkeypatch.setitem(sys.modules, 'cuda', SimpleNamespace(cudart=cu))
    monkeypatch.setattr(native, 'version', lambda key: '12.6.2.post1' if key == 'cuda-python' else None)
    monkeypatch.setattr(native, 'subprocess', SimpleNamespace(run=lambda *a, **kw: pytest.fail('build')))
    return engine, cu


@pytest.fixture
def plan(tmp_path):
    directory = tmp_path / 'native-ee628ba04254f7db-10.3.0-sm87-fp16'
    directory.mkdir(mode=0o700)
    target = directory / 'best.plan'
    target.write_bytes(b'local-plan')
    target.chmod(0o600)
    return target


def test_build_exact_arguments_no_overwrite(tmp_path, monkeypatch):
    root = tmp_path / 'private cache'
    calls = []

    def export(argv, check):
        assert check
        assert argv[0] == '/usr/src/tensorrt/bin/trtexec'
        model = Path(native.get_package_share_directory('xiaolan_yolo_detection')) / 'models/best.onnx'
        assert argv[1] == f'--onnx={model}'
        assert argv[3:] == ['--fp16', '--memPoolSize=workspace:512',
                            '--builderOptimizationLevel=3', '--skipInference']
        file = Path(argv[2].removeprefix('--saveEngine='))
        assert file.parent.parent.parent == root
        assert file.parent.stat().st_mode & 0o777 == 0o700
        file.write_bytes(b'local-plan')
        file.chmod(0o664)
        calls.append(file)

    monkeypatch.setattr(native.subprocess, 'run', export)
    monkeypatch.setattr(sys, 'argv', ['build_detector_engine', '--engine-cache-dir', str(root)])
    native.main()
    expected = root / 'native-ee628ba04254f7db-10.3.0-sm87-fp16/best.plan'
    assert native._plan_bytes(expected) == b'local-plan'
    assert expected.stat().st_mode & 0o777 == 0o600
    assert all(p.stat().st_mode & 0o777 == 0o700 for p in (root, expected.parent))
    with pytest.raises(FileExistsError):
        native.build(root)
    assert len(calls) == 1 and not calls[0].parent.exists()


@pytest.mark.parametrize('failure', ['empty', 'exit', 'race'])
def test_build_failure_cleanup(tmp_path, monkeypatch, failure):
    def export(argv, check):
        file = Path(argv[2].removeprefix('--saveEngine='))
        file.write_bytes(b'' if failure == 'empty' else b'new')
        if failure == 'exit':
            raise subprocess.CalledProcessError(1, argv)
        if failure == 'race':
            (file.parent.parent / 'best.plan').write_bytes(b'keep')

    monkeypatch.setattr(native.subprocess, 'run', export)
    with pytest.raises((ValueError, FileExistsError, subprocess.CalledProcessError)):
        native.build(tmp_path)
    cache, = tmp_path.iterdir()
    if failure == 'race':
        assert (cache / 'best.plan').read_bytes() == b'keep'
    else:
        assert not list(cache.iterdir())


@pytest.mark.parametrize('bad', ['empty', 'relative', 'missing', 'root', 'directory', 'file',
                                 'link', 'directory_link', 'owner', 'digest', 'trt', 'cuda'])
def test_cache_validation(tmp_path, plan, platform, monkeypatch, bad):
    root = tmp_path
    if bad in ('empty', 'relative', 'missing'):
        root = {'empty': '', 'relative': 'relative', 'missing': tmp_path / 'absent'}[bad]
    elif bad in ('root', 'directory', 'file'):
        {'root': root, 'directory': plan.parent, 'file': plan}[bad].chmod(0o770)
    elif bad in ('link', 'directory_link'):
        path = plan if bad == 'link' else plan.parent
        target = path.rename(tmp_path / 'real')
        path.symlink_to(target)
    elif bad == 'owner':
        uid = os.geteuid()
        monkeypatch.setattr(os, 'geteuid', lambda: uid + 1)
    elif bad == 'digest':
        (root / 'models').mkdir()
        (root / 'models/best.onnx').write_bytes(b'untrusted')
        monkeypatch.setattr(native, 'get_package_share_directory', lambda _: root)
    elif bad == 'trt':
        monkeypatch.setattr(sys.modules['tensorrt'], '__version__', '11.0')
    else:
        monkeypatch.setattr(native, 'version', lambda _: '13')
    with pytest.raises((OSError, ValueError, RuntimeError)):
        native.NativeDetector(root)
    assert not platform[1].events


@pytest.mark.parametrize('field,value', [
    ('num_io_tensors', 3), ('num_optimization_profiles', 2), ('names', ['images', 'labels']),
    ('modes', {'images': 'output'}), ('shapes', {'images': (-1, 3, 416, 416)}),
    ('shapes', {'images': native.INPUT, 'output0': (1, 3549, 5)}), ('format', 'chw4'),
    ('dtype', 'fp16'), ('location', 'host'),
])
def test_wrong_engine_rejected_before_allocation(plan, platform, field, value):
    engine, cu = platform
    setattr(engine, field, value)
    with pytest.raises(ValueError):
        native.NativeDetector(plan.parents[1])
    assert not cu.events


def test_reuse_addresses_and_validate_input(plan, platform):
    _, cu = platform
    detector = native.NativeDetector(plan.parents[1])
    tensor = np.ones(native.INPUT, np.float32)
    for invalid in (tensor[:, :2], tensor[..., ::-1], tensor.astype(np.float64)):
        with pytest.raises(ValueError):
            detector.infer(invalid)
    out = detector.infer(tensor)
    other = tensor.copy()
    assert detector.infer(other) is out and out.shape == native.OUTPUT and not out.any()
    assert cu.sent[:2] == [cu.sent[0]] * 2 and cu.sent[2:] == [tensor.ctypes.data, other.ctypes.data]
    assert cu.events == ['context', 'stream', 'alloc', 'alloc',
                         'upload', 'execute', 'download', 'sync',
                         'begin', 'capture', 'end', 'instantiate', 'release_graph'] + [
        'upload', 'launch', 'download', 'sync'] * 3
    detector.close()
    detector.close()
    assert cu.events[-5:] == ['sync', 'release_instance', 'free', 'free', 'destroy']
    assert not cu.buffers and cu.events.count('destroy') == 1
    with pytest.raises(RuntimeError, match='closed'):
        detector.infer(tensor)


@pytest.mark.parametrize('failure', ['deserialize', 'context', 'allocate', 'bind', 'copy',
                                     'execute', 'sync', 'nan', 'free', 'runtime'])
def test_native_failure_releases_resources(plan, platform, failure):
    _, cu = platform
    with pytest.raises((ValueError, RuntimeError)):
        if failure in ('free', 'runtime'):
            detector = native.NativeDetector(plan.parents[1])
            if failure == 'free':
                cu.fail = 'free'
                detector.close()
            else:
                cu.fail = 'launch'
                detector.infer(np.ones(native.INPUT, np.float32))
        else:
            cu.fail = failure
            native.NativeDetector(plan.parents[1])
    assert not cu.buffers
    assert cu.events.count('stream') == cu.events.count('destroy')
    assert cu.events.count('alloc') == cu.events.count('free')


@pytest.mark.parametrize('failure', [
    'begin', 'capture_false', 'capture_exception', 'end', 'null_graph', 'instantiate',
    'null_instance', 'release_graph', 'upload', 'launch', 'download', 'replay_sync',
    'replay_nan', 'mismatch', 'release_instance',
])
def test_graph_error_stops_without_fallback(plan, platform, failure):
    _, cu = platform
    cu.fail = failure
    if failure == 'release_instance':
        detector = native.NativeDetector(plan.parents[1])
        with pytest.raises(RuntimeError, match='cudaGraphExecDestroy'):
            detector.close()
        detector.close()
    else:
        with pytest.raises(RuntimeError):
            native.NativeDetector(plan.parents[1])
    assert not cu.capturing and cu.graph is None and cu.instance is None and not cu.buffers
    assert cu.events.count('begin') == cu.events.count('execute') == 1
    assert cu.events.count('end') == int(failure != 'begin')
    assert cu.events.count('release_graph') == int(failure not in ('begin', 'end', 'null_graph'))
    assert cu.events.count('release_instance') == int(
        'instantiate' in cu.events and failure not in ('instantiate', 'null_instance'))
    assert cu.events[-3:] == ['free', 'free', 'destroy']


@pytest.mark.parametrize('failure', ['upload', 'launch', 'download', 'replay_sync'])
def test_runtime_graph_error_is_terminal(plan, platform, failure):
    _, cu = platform
    detector = native.NativeDetector(plan.parents[1])
    cu.fail = failure
    tensor = np.ones(native.INPUT, np.float32)
    with pytest.raises(RuntimeError):
        detector.infer(tensor)
    assert detector.context is None
    with pytest.raises(RuntimeError, match='closed'):
        detector.infer(tensor)
    detector.close()
    assert cu.events.count('capture') == cu.events.count('execute') == 1
    assert cu.events[-5:] == ['sync', 'release_instance', 'free', 'free', 'destroy']
    assert cu.events.count('destroy') == 1 and not cu.buffers


@pytest.mark.parametrize('failure', [None, 'bind_second', 'copy_second', 'nan_second',
                                     'mismatch_second', 'shape_second', 'mode_second'])
def test_graph_multiple_named_outputs(platform, failure):
    engine, cu = platform
    cu.fail = failure
    shape = (1, 3, 480, 640)
    outputs = dict(output0=(1, 40, 6300), output1=(1, 32, 120, 160))
    engine.names = ('output1', 'images', 'output0')
    engine.num_io_tensors = 3
    engine.shapes = dict(images=shape, **outputs)
    engine.modes['output1'] = 'input' if failure == 'mode_second' else 'output'
    cu.sizes = {101 + i: int(np.prod(s)) * 4 for i, s in enumerate(engine.shapes.values())}
    if failure == 'shape_second':
        engine.shapes['output1'] = (1, 32, 160, 120)
    if failure:
        with pytest.raises((ValueError, RuntimeError)):
            native.TensorRTGraph(b'local-plan', shape, outputs)
    else:
        graph = native.TensorRTGraph(b'local-plan', shape, outputs)
        results = graph.infer(np.ones(shape, np.float32))
        again = graph.infer(np.zeros(shape, np.float32))
        for name, expected in outputs.items():
            assert results[name].shape == expected and again[name] is results[name]
        assert results['output1'].flat[0] == 2. and not results['output0'].any()
        assert cu.events.count('launch') == 3 and cu.events.count('capture') == 1
        assert cu.events.count('download') == 8 and cu.events.count('alloc') == 3
        graph.close()
        assert cu.events[-6:] == ['sync', 'release_instance', 'free', 'free', 'free', 'destroy']
    assert not cu.buffers and cu.instance is None and cu.graph is None
    assert cu.events.count('alloc') == cu.events.count('free')
    assert cu.events.count('stream') == cu.events.count('destroy')


@pytest.fixture
def orin(platform, monkeypatch):
    engine, cu = platform
    monkeypatch.setattr(native.platform, 'machine', lambda: 'aarch64')
    monkeypatch.setattr(sys, 'platform', 'linux')
    monkeypatch.delenv('HEXAPOD_TRT_ZERO_COPY', raising=False)
    gpu = SimpleNamespace(major=8, minor=7, integrated=1, canMapHostMemory=1, unifiedAddressing=1)
    monkeypatch.setattr(cu, 'cudaGetDeviceProperties', lambda index: (0, gpu))
    return engine, cu, gpu


@pytest.mark.parametrize('disabled', ['flag', 'arch', 'os', 'major', 'minor', 'integrated',
                                      'canMapHostMemory', 'unifiedAddressing', 'unknown'])
def test_unmapped_platform_keeps_device_copies(plan, orin, monkeypatch, disabled):
    _, cu, gpu = orin
    if disabled == 'flag':
        monkeypatch.setenv('HEXAPOD_TRT_ZERO_COPY', '0')
    elif disabled == 'arch':
        monkeypatch.setattr(native.platform, 'machine', lambda: 'x86_64')
    elif disabled == 'os':
        monkeypatch.setattr(sys, 'platform', 'darwin')
    elif disabled == 'unknown':
        del gpu.integrated
    else:
        setattr(gpu, disabled, 0)
    graph = native.TensorRTGraph(b'local-plan', native.INPUT, {'output0': native.OUTPUT})
    assert not graph.zero_copy and not graph.input_tensor.any()
    graph.input_tensor.fill(.25)
    graph.infer(graph.input_tensor)
    assert cu.events.count('alloc') == 2
    assert cu.events.count('upload') == cu.events.count('download') == 3
    graph.close()
    assert not cu.buffers


@pytest.fixture
def mapped(orin):
    engine, cu, _ = orin
    cu.cudaHostRegisterMapped = 2
    cu.registered = {}
    cu.run_pending = False
    cu.inputs = []

    def register(addr, size, flag):
        page = os.sysconf('SC_PAGE_SIZE')
        assert flag == 2 and addr % page == 0
        expected = cu.sizes[101 + len(cu.registered)]
        assert size == (expected + page - 1) // page * page
        for base, length in cu.registered.items():
            assert addr + size <= base or base + length <= addr
        if cu.fail == 'register' and cu.registered:
            return (1,)
        cu.registered[addr] = size
        cu.events.append('register')
        return (0,)

    def pointer(addr, flags):
        assert addr in cu.registered and flags == 0
        if len(cu.registered) == 2:
            if cu.fail == 'pointer':
                return 1, None
            if cu.fail == 'null':
                return 0, 0
            if cu.fail == 'unaligned':
                return 0, addr + 128
        return 0, addr + 256  # Deliberately distinct from the CPU address.

    def unregister(addr):
        assert cu.instance is None and 'sync' in cu.events
        assert addr == next(reversed(cu.registered))
        cu.registered.pop(addr)
        cu.events.append('unregister')
        return (int(cu.fail == 'unregister'),)

    def execute(stream_handle):
        assert stream_handle == 12 and cu.instance is None
        assert list(engine.bound.values()) == [p + 256 for p in cu.registered]
        if cu.capturing:
            cu.events.append('capture')
            return cu.fail != 'capture_false'
        cu.events.append('execute')
        cu.run_pending = cu.fail != 'execute'
        return cu.run_pending

    def launch(instance, stream):
        assert stream == 12 and instance is cu.instance and instance is not None
        cu.events.append('launch')
        cu.run_pending = cu.fail != 'launch'
        return (int(not cu.run_pending),)

    sync = cu.cudaStreamSynchronize

    def synchronize(stream):
        if cu.run_pending:
            src, *outputs = cu.registered
            first = ctypes.c_float.from_address(src).value
            if len(cu.inputs) < 2:
                assert not any(ctypes.string_at(src, cu.sizes[101]))
            cu.inputs.append(first)
            for i, dst in enumerate(outputs):
                ctypes.memset(dst, 0, cu.sizes[102 + i])
                value = first + i
                if cu.instance and cu.fail == 'mismatch':
                    value += 1.
                if cu.fail == 'nan':
                    value = float('nan')
                ctypes.c_float.from_address(dst).value = value
            cu.run_pending = False
        return sync(stream)

    cu.cudaHostRegister = register
    cu.cudaHostGetDevicePointer = pointer
    cu.cudaHostUnregister = unregister
    cu.cudaStreamSynchronize = synchronize
    cu.cudaGraphLaunch = launch
    engine.execute_async_v3 = execute
    return engine, cu


def test_mapped_detector_direct_and_external(plan, mapped, monkeypatch):
    _, cu = mapped
    detector = native.NativeDetector(plan.parents[1])
    assert detector.zero_copy and cu.inputs == [0., 0.]
    assert list(cu.registered) == [detector.input_tensor.ctypes.data, detector.output.ctypes.data]
    assert detector.input_tensor.flags.c_contiguous and detector.input_tensor.flags.writeable
    detector.input_tensor.fill(.25)
    with monkeypatch.context() as patch:
        patch.setattr(np, 'copyto', lambda *args: pytest.fail('redundant input copy'))
        assert detector.infer(detector.input_tensor).flat[0] == .25
    external = np.full(native.INPUT, .75, np.float32)
    assert detector.infer(external) is detector.output
    assert np.array_equal(detector.input_tensor, external)
    assert cu.inputs == [0., 0., .25, .75] and detector.output.flat[0] == .75
    detector.close()
    detector.close()
    assert not cu.registered and cu.events.count('destroy') == 1
    assert not set(cu.events).intersection({'alloc', 'upload', 'download', 'free'})
    assert cu.events[-5:] == ['sync', 'release_instance', 'unregister', 'unregister', 'destroy']


def test_mapped_multiple_outputs(mapped):
    engine, cu = mapped
    shape = (1, 3, 384, 640)
    outputs = {'output0': (1, 40, 5040), 'output1': (1, 32, 96, 160)}
    engine.names = ('output1', 'images', 'output0')
    engine.num_io_tensors = 3
    engine.shapes = dict(images=shape, **outputs)
    engine.modes['output1'] = 'output'
    cu.sizes = {101 + i: int(np.prod(s)) * 4 for i, s in enumerate(engine.shapes.values())}
    graph = native.TensorRTGraph(b'local-plan', shape, outputs)
    assert graph.zero_copy and len(cu.registered) == 3
    data = graph.infer(np.full(shape, .5, np.float32))
    assert data['output0'].flat[0] == .5 and data['output1'].flat[0] == 1.5
    assert all(tensor.ctypes.data in cu.registered for tensor in data.values())
    graph.close()
    assert not cu.registered and cu.events.count('unregister') == 3
    assert not set(cu.events).intersection({'alloc', 'upload', 'download', 'free'})


@pytest.mark.parametrize('failure', ['register', 'pointer', 'unaligned', 'null', 'bind',
                                     'execute', 'capture_false', 'nan', 'mismatch', 'launch',
                                     'replay_sync', 'release_instance', 'unregister'])
def test_mapped_failures_are_terminal(plan, mapped, failure):
    _, cu = mapped
    with pytest.raises(RuntimeError):
        if failure in ('launch', 'replay_sync', 'release_instance', 'unregister'):
            graph = native.NativeDetector(plan.parents[1])
            cu.fail = failure
            if failure in ('launch', 'replay_sync'):
                graph.infer(graph.input_tensor)
            else:
                graph.close()
        else:
            cu.fail = failure
            native.NativeDetector(plan.parents[1])
    if failure in ('launch', 'replay_sync', 'release_instance', 'unregister'):
        assert graph.context is graph.stream is None
        graph.close()
        with pytest.raises(RuntimeError, match='closed'):
            graph.infer(graph.input_tensor)
    assert cu.graph is cu.instance is None and not cu.registered
    assert cu.events.count('register') == cu.events.count('unregister') == (1 if failure == 'register' else 2)
    assert cu.events[-1] == 'destroy' and cu.events.count('destroy') == 1
    assert not set(cu.events).intersection({'alloc', 'upload', 'download', 'free'})
