import hashlib
import os
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from xiaolan_yolo_detection.msg import XiaolanDetection
from .camera import fresh, pixels
from .yolo_core import Letterbox, best_box


CPU = 'CPUExecutionProvider'
CUDA = 'CUDAExecutionProvider'
TRT = 'TensorrtExecutionProvider'


def engine_cache(model, directory, trt_version):
    import onnxruntime as ort

    if not directory:
        raise ValueError('tensorrt requires an explicit trusted engine_cache_dir')
    root = Path(directory).expanduser()
    if not root.is_absolute() or root.is_symlink():
        raise ValueError('engine_cache_dir must be an absolute non-symlink directory')
    identity = hashlib.sha256(model.read_bytes()).hexdigest()[:16]
    cache = root / f'{identity}-{ort.__version__}-{trt_version}-fp16'
    for path in (root, cache):
        path.mkdir(mode=0o700, parents=True, exist_ok=True)
        info = path.stat()
        if path.is_symlink() or info.st_uid != os.geteuid() or info.st_mode & 0o022:
            raise ValueError('TensorRT cache must be owned by the current user and private to writers')
    return cache.resolve()


def create_session(model, backend, engine_cache_dir):
    import onnxruntime as ort

    providers = {'cpu': [CPU], 'cuda': [CUDA, CPU], 'tensorrt': [TRT, CUDA, CPU]}.get(backend)
    if providers is None:
        raise ValueError('backend must be cpu, cuda or tensorrt')
    available = ort.get_available_providers()
    for provider in providers:
        if provider not in available:
            raise RuntimeError(f'{backend} requires {provider}, available: {available}')
    required = providers[0]
    if backend == 'tensorrt':
        try:
            import tensorrt as trt
        except ImportError as exc:
            raise RuntimeError('tensorrt requires the local NVIDIA TensorRT bindings') from exc
        cache = engine_cache(model, engine_cache_dir, trt.__version__)
        providers[0] = (TRT, {
            'trt_fp16_enable': True, 'trt_engine_cache_enable': True,
            'trt_engine_cache_path': str(cache), 'trt_max_workspace_size': 536870912,
            'trt_builder_optimization_level': 3,
        })
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(str(model), options, providers=providers)
    session.disable_fallback()
    # Provider selection may already have fallen back in the constructor.
    actual = session.get_providers()
    if not actual or actual[0] != required:
        raise RuntimeError(f'{backend} requested {required}, session activated {actual}')
    name = session.get_inputs()[0].name
    output = session.run(None, {name: np.zeros((1, 3, 416, 416), dtype=np.float32)})
    if (session.get_providers()[:1] != [required] or not output
            or not all(np.isfinite(tensor).all() for tensor in output)):
        raise RuntimeError(f'{backend} warmup failed')
    return session


class _NativeLetterbox:
    """Use the detector graph's input directly, preserving Letterbox pixel rounding."""

    def __init__(self, tensor):
        self.tensor = tensor
        self.size = tensor.shape[-1]
        self.canvas = np.empty((self.size, self.size, 3), np.uint8)
        self.lut = (np.arange(256, dtype=np.float64) * (1. / 255)).astype(np.float32)

    def prepare(self, rgb):
        import cv2

        height, width = rgb.shape[:2]
        ratio = min(self.size / width, self.size / height)
        nw, nh = round(width * ratio), round(height * ratio)
        left, top = (self.size - nw) // 2, (self.size - nh) // 2
        self.canvas.fill(114)
        bgr = rgb.strides[2] < 0
        source = rgb[:, :, ::-1] if bgr else rgb
        cv2.resize(source, (nw, nh), dst=self.canvas[top:top + nh, left:left + nw])
        planes = cv2.split(self.canvas)
        for plane, channel in zip(planes[::-1] if bgr else planes, self.tensor[0]):
            cv2.LUT(plane, self.lut, dst=channel)
        return self.tensor, (nw / width, nh / height, left, top, width, height)


class Detector(Node):
    def __init__(self):
        super().__init__('xiaolan_yolo_node')
        self.native = None
        try:
            backend = self.declare_parameter('backend', 'cpu').value
            cache = self.declare_parameter('engine_cache_dir', '').value
            if backend == 'tensorrt_native':
                import cv2
                from .native import NativeDetector

                cv2.setNumThreads(1)
                self.native = NativeDetector(cache)
                self.preprocess = _NativeLetterbox(self.native.input_tensor)
                self._credits = 1
                self.get_logger().info('Native TensorRT warmup complete on CUDA device 0, '
                                       f'zero_copy={self.native.zero_copy}')
            else:
                root = Path(get_package_share_directory('xiaolan_yolo_detection'))
                self.session = create_session(root / 'models' / 'best.onnx', backend, cache)
                self.get_logger().info('ONNX warmup complete on ' + self.session.get_providers()[0])
                self.input_name = self.session.get_inputs()[0].name
                self.preprocess = Letterbox(416)
            self.confidence = self.declare_parameter('conf_threshold', .5).value
            self.out = self.create_publisher(XiaolanDetection, 'xiaolan/detection', 5)
            self.latest = None
            self.create_subscription(Image, 'camera/color/image_raw', self.receive, qos_profile_sensor_data)
            self.create_timer(1 / 15, self._native_tick if self.native is not None else self.infer)
        except BaseException:
            self.destroy_node()
            raise

    def destroy_node(self):
        try:
            if self.native is not None:
                self.native.close()
        finally:
            super().destroy_node()

    def receive(self, msg):
        self.latest = msg
        if self.native is not None:
            self._consume_latest()

    def _native_tick(self):
        # Keep one frame of slack for camera jitter, with no backlog of images.
        self._credits = min(2, self._credits + 1)
        self._consume_latest()

    def _consume_latest(self):
        if self.latest is not None and self._credits:
            self._credits -= 1
            self.infer()

    def infer(self):
        image, self.latest = self.latest, None
        if image is None:
            return
        out = XiaolanDetection(header=image.header, image_width=image.width,
                               image_height=image.height, reason='NO_DETECTION')
        try:
            if not fresh(self, image):
                raise ValueError('STALE_RGB_INPUT')
            if image.encoding not in ('rgb8', 'bgr8'):
                raise ValueError('INVALID_RGB_ENCODING')
            tensor, mapping = self.preprocess.prepare(pixels(image))
            start = time.monotonic()
            raw = (self.native.infer(tensor) if self.native is not None else
                   self.session.run(None, {self.input_name: tensor})[0])
            out.inference_ms = (time.monotonic() - start) * 1000
            box = best_box(raw, mapping, self.confidence)
            if not fresh(self, image):
                raise ValueError('STALE_RGB_RESULT')
            if box:
                out.bbox_x, out.bbox_y, out.bbox_width, out.bbox_height, out.confidence = box
                out.center_u = out.bbox_x + (out.bbox_width - 1) // 2
                out.center_v = out.bbox_y + (out.bbox_height - 1) // 2
                out.detected, out.reason = True, 'DETECTED'
        except Exception as error:
            out.reason = str(error)
        self.out.publish(out)
