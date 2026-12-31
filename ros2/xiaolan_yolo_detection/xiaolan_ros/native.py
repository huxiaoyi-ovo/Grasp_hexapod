"""Offline detector builder and a shared, fixed-shape TensorRT CUDA Graph."""

import argparse
from contextlib import ExitStack
import hashlib
from importlib.metadata import version
import os
from pathlib import Path
import platform
import re
import stat
import subprocess
import sys
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
import numpy as np


MODEL_SHA = 'ee628ba04254f7dbdad92ee8b75130433166094329d7e05d30f26c3205055419'
INPUT = (1, 3, 416, 416)
OUTPUT = (1, 5, 3549)


def _cuda(cu, call, *args):
    status, *result = call(*args)
    if status != cu.cudaError_t.cudaSuccess:
        raise RuntimeError(f'{call.__name__} failed with {status}')
    return result[0] if result else None


def _platform():
    import tensorrt as trt
    from cuda import cudart as cu

    if not re.fullmatch(r'10\.3(?:\.\d+)*', trt.__version__) or version('cuda-python') != '12.6.2.post1':
        raise RuntimeError('requires local TensorRT 10.3 and cuda-python==12.6.2.post1')
    _cuda(cu, cu.cudaSetDevice, 0)
    gpu = _cuda(cu, cu.cudaGetDeviceProperties, 0)
    return trt, cu, f'sm{gpu.major}{gpu.minor}'


def _private(path, create):
    if create:
        path.mkdir(mode=0o700, exist_ok=True)
    info = path.lstat()
    if (not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid()
            or stat.S_IMODE(info.st_mode) != 0o700):
        raise ValueError(f'expected an owned private 0700 directory: {path}')


def _assets(directory, create=False):
    root = Path(directory)
    if not root.is_absolute() or root.resolve() != root:
        raise ValueError('tensorrt_native requires an absolute non-symlink engine_cache_dir')
    model = Path(get_package_share_directory('xiaolan_yolo_detection')) / 'models/best.onnx'
    if not model.is_absolute() or hashlib.sha256(model.read_bytes()).hexdigest() != MODEL_SHA:
        raise ValueError('unsupported installed best.onnx SHA256')
    _private(root, create)
    trt, cu, device = _platform()
    cache = root / f'native-{MODEL_SHA[:16]}-{trt.__version__}-{device}-fp16'
    _private(cache, create)
    return model, cache / 'best.plan', trt, cu


def _plan_bytes(path):
    info = path.lstat()
    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
            or stat.S_IMODE(info.st_mode) != 0o600 or not info.st_size):
        raise ValueError('expected an owned non-empty 0600 TensorRT plan')

    def no_links(name, flags):
        return os.open(name, flags | os.O_NOFOLLOW | os.O_NONBLOCK)

    with open(path, 'rb', opener=no_links) as stream:
        opened = os.fstat(stream.fileno())
        if not os.path.samestat(info, opened) or info.st_mode != opened.st_mode or info.st_uid != opened.st_uid:
            raise ValueError('plan changed while opening')
        data = stream.read()
        if len(data) != info.st_size:
            raise ValueError('plan changed while reading')
        return data


def build(directory):
    model, target, _, _ = _assets(directory, create=True)
    if target.exists() or target.is_symlink():
        raise FileExistsError(f'plan already exists: {target}')
    with TemporaryDirectory(dir=target.parent) as staging:
        plan = Path(staging) / 'best.plan'
        subprocess.run(['/usr/src/tensorrt/bin/trtexec', f'--onnx={model}', f'--saveEngine={plan}',
                        '--fp16', '--memPoolSize=workspace:512', '--builderOptimizationLevel=3',
                        '--skipInference'], check=True)
        info = plan.lstat()
        if (not stat.S_ISREG(info.st_mode) or not info.st_size or info.st_nlink != 1
                or info.st_uid != os.geteuid()):
            raise ValueError('trtexec did not produce a valid private plan')
        plan.chmod(0o600)
        os.link(plan, target, follow_symlinks=False)
    return target


def main():
    parser = argparse.ArgumentParser(description='Build the installed detector plan offline once.')
    parser.add_argument('--engine-cache-dir', required=True)
    args = parser.parse_args()
    try:
        print(build(args.engine_cache_dir))
    except (OSError, ValueError, RuntimeError, ImportError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))


def _validate(engine, trt, input_shape, outputs):
    shapes = {'images': input_shape, **outputs}
    if (engine is None or engine.num_io_tensors != len(shapes)
            or engine.num_optimization_profiles != 1
            or {engine.get_tensor_name(i) for i in range(len(shapes))} != set(shapes)):
        raise ValueError('unexpected TensorRT engine, I/O names or profile count')
    for name, shape in shapes.items():
        mode = trt.TensorIOMode.INPUT if name == 'images' else trt.TensorIOMode.OUTPUT
        if (engine.get_tensor_mode(name) != mode or tuple(engine.get_tensor_shape(name)) != shape
                or engine.get_tensor_format(name) != trt.TensorFormat.LINEAR
                or engine.get_tensor_dtype(name) != trt.float32
                or engine.get_tensor_location(name) != trt.TensorLocation.DEVICE):
            raise ValueError(f'unexpected TensorRT binding: {name}')


def _can_map_host(cu):
    if (os.environ.get('HEXAPOD_TRT_ZERO_COPY') == '0' or sys.platform != 'linux'
            or platform.machine() != 'aarch64'):
        return False
    gpu = _cuda(cu, cu.cudaGetDeviceProperties, 0)
    return ((gpu.major, gpu.minor) == (8, 7) and all(getattr(gpu, name, False)
            for name in ('integrated', 'canMapHostMemory', 'unifiedAddressing')))


def _unregister(cu, view):
    # Keep the array (and its backing allocation) alive through unregistration.
    _cuda(cu, cu.cudaHostUnregister, view.ctypes.data)


class TensorRTGraph:
    """One executor and stream. Named output arrays are reused on every inference."""

    def __init__(self, plan, input_shape, outputs, *, bindings=None):
        if not outputs or 'images' in outputs:
            raise ValueError('expected distinct named outputs')
        trt, self.cu = bindings or _platform()[:2]
        self.input_shape = input_shape
        self.cleanup = ExitStack()
        self.stream = None
        self.graph_exec = None
        self.buffers = {}
        try:
            self.logger = trt.Logger(trt.Logger.WARNING)
            self.runtime = trt.Runtime(self.logger)
            self.engine = self.runtime.deserialize_cuda_engine(plan)
            _validate(self.engine, trt, input_shape, outputs)
            self.context = self.engine.create_execution_context()
            if self.context is None:
                raise RuntimeError('TensorRT context creation failed')
            cu = self.cu
            self.zero_copy = _can_map_host(cu)
            self.stream = _cuda(cu, cu.cudaStreamCreate)
            self.cleanup.callback(_cuda, cu, cu.cudaStreamDestroy, self.stream)
            self.outputs = {}
            for name, shape in {'images': input_shape, **outputs}.items():
                tensor, ptr = self._buffer(shape)
                self.buffers[name] = ptr
                if not self.context.set_tensor_address(name, int(ptr)):
                    raise RuntimeError(f'TensorRT binding failed: {name}')
                if name == 'images':
                    self.input_tensor = tensor
                else:
                    self.outputs[name] = tensor
            self.input_tensor.fill(0.)
            self._run(self.input_tensor, warmup=True)
            reference = {name: output.copy() for name, output in self.outputs.items()}
            if not all(np.isfinite(output).all() for output in reference.values()):
                raise RuntimeError('non-finite native TensorRT warmup')
            self._capture()
            replay = self._run(self.input_tensor)
            if not all(np.isfinite(output).all() and np.array_equal(reference[name], output)
                       for name, output in replay.items()):
                raise RuntimeError('native TensorRT graph warmup mismatch')
        except BaseException:
            self.close()
            raise

    def _buffer(self, shape):
        cu = self.cu
        if not self.zero_copy:
            tensor = np.empty(shape, np.float32)
            ptr = _cuda(cu, cu.cudaMalloc, tensor.nbytes)
            self.cleanup.callback(_cuda, cu, cu.cudaFree, ptr)
            return tensor, ptr

        page = os.sysconf('SC_PAGE_SIZE')
        size = int(np.prod(shape)) * np.dtype(np.float32).itemsize
        rounded = ((size + page - 1) // page) * page
        raw = np.empty(rounded + page, np.uint8)
        offset = -raw.ctypes.data % page
        view = raw[offset:offset + size].view(np.float32).reshape(shape)
        addr = view.ctypes.data
        _cuda(cu, cu.cudaHostRegister, addr, rounded, cu.cudaHostRegisterMapped)
        self.cleanup.callback(_unregister, cu, view)
        ptr = _cuda(cu, cu.cudaHostGetDevicePointer, addr, 0)
        if ptr is None or int(ptr) <= 0 or int(ptr) % 256:
            raise RuntimeError('invalid CUDA mapped device pointer')
        return view, ptr

    def _enqueue(self):
        if not self.context.execute_async_v3(stream_handle=int(self.stream)):
            raise RuntimeError('native TensorRT inference failed')

    def _capture(self):
        cu = self.cu
        with ExitStack() as captured:
            _cuda(cu, cu.cudaStreamBeginCapture, self.stream,
                  cu.cudaStreamCaptureMode.cudaStreamCaptureModeThreadLocal)
            try:
                self._enqueue()
            finally:
                # End every successful begin, including a failed TensorRT enqueue.
                graph = _cuda(cu, cu.cudaStreamEndCapture, self.stream)
                if graph is None or not int(graph):
                    raise RuntimeError('invalid CUDA graph capture')
                captured.callback(_cuda, cu, cu.cudaGraphDestroy, graph)
            instance = _cuda(cu, cu.cudaGraphInstantiate, graph, 0)
            if instance is None or not int(instance):
                raise RuntimeError('invalid CUDA graph instance')
            self.graph_exec = instance

    def _run(self, tensor, *, warmup=False):
        cu = self.cu
        if self.zero_copy:
            if tensor is not self.input_tensor:
                np.copyto(self.input_tensor, tensor)
        else:
            _cuda(cu, cu.cudaMemcpyAsync, self.buffers['images'], tensor.ctypes.data, tensor.nbytes,
                  cu.cudaMemcpyKind.cudaMemcpyHostToDevice, self.stream)
        if warmup:
            self._enqueue()
        else:
            _cuda(cu, cu.cudaGraphLaunch, self.graph_exec, self.stream)
        if not self.zero_copy:
            for name, output in self.outputs.items():
                _cuda(cu, cu.cudaMemcpyAsync, output.ctypes.data, self.buffers[name],
                      output.nbytes, cu.cudaMemcpyKind.cudaMemcpyDeviceToHost, self.stream)
        _cuda(cu, cu.cudaStreamSynchronize, self.stream)
        return self.outputs

    def infer(self, tensor):
        if self.stream is None:
            raise RuntimeError('native TensorRT graph is closed')
        if (not isinstance(tensor, np.ndarray) or tensor.shape != self.input_shape
                or tensor.dtype != np.float32 or not tensor.flags.c_contiguous):
            expected = ','.join(map(str, self.input_shape))
            raise ValueError(f'expected contiguous float32 input [{expected}]')
        try:
            return self._run(tensor)
        except BaseException:
            self.close()
            raise

    def close(self):
        try:
            try:
                if self.stream is not None:
                    _cuda(self.cu, self.cu.cudaStreamSynchronize, self.stream)
            finally:
                self.stream = None
                instance, self.graph_exec = self.graph_exec, None
                if instance is not None:
                    _cuda(self.cu, self.cu.cudaGraphExecDestroy, instance)
        finally:
            self.context = None
            try:
                self.cleanup.close()
            finally:
                self.buffers.clear()
                self.engine = self.runtime = self.logger = None


class NativeDetector(TensorRTGraph):
    def __init__(self, directory):
        _, path, trt, cu = _assets(directory)
        super().__init__(_plan_bytes(path), INPUT, {'output0': OUTPUT}, bindings=(trt, cu))
        self.output = self.outputs['output0']

    def infer(self, tensor):
        return super().infer(tensor)['output0']
