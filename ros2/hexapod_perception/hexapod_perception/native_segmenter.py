"""Static Xiaolan segmentation on TensorRT, without a training runtime."""

from time import monotonic_ns

import cv2
import numpy as np

from xiaolan_ros.native import TensorRTGraph
from .segmenter import _combine_instances, _engine_inputs
from .trt_engine import NAMES, SIZE, check_engine, output_shapes

INPUT = (1, 3, *SIZE)
OUTPUTS = output_shapes(SIZE)
INPUT_SIZES = _engine_inputs(SIZE)
LUT = np.arange(256, dtype=np.float32) / 255


def prepare(rgb, tensor):
    size = tensor.shape[-2:]
    if (rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3
            or rgb.shape[:2] not in _engine_inputs(size)):
        raise ValueError('expected RGB uint8 input matching the static engine')
    bgr = rgb.strides[2] < 0
    if bgr:
        rgb = rgb[:, :, ::-1]
    if rgb.shape[1] == 848:
        resized = cv2.resize(rgb, (640, 362), interpolation=cv2.INTER_LINEAR)
        pad = (size[0] - resized.shape[0]) // 2
        rgb = cv2.copyMakeBorder(resized, pad, pad, 0, 0, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    planes = cv2.split(rgb)
    for plane, channel in zip(planes[::-1] if bgr else planes, tensor[0]):
        cv2.LUT(plane, LUT, dst=channel)


def nms(boxes, scores, classes):
    """Class offsets and stable order match the four-class raw segmentation head."""
    shifted = boxes + classes[:, None].astype(np.float32) * 7680
    extent = shifted[:, 2:] - shifted[:, :2]
    areas = extent[:, 0] * extent[:, 1]
    order = np.argsort(-scores, kind='stable')
    keep = []
    while order.size and len(keep) < 300:
        index, others = order[0], order[1:]
        keep.append(index)
        lower = np.maximum(shifted[index, :2], shifted[others, :2])
        upper = np.minimum(shifted[index, 2:], shifted[others, 2:])
        overlap = np.maximum(upper - lower, 0.)
        inter = overlap[:, 0] * overlap[:, 1]
        union = areas[index] + areas[others] - inter
        iou = np.divide(inter, union, out=np.zeros_like(inter), where=union > 0.)
        order = others[iou <= .7]
    return np.asarray(keep, dtype=np.intp)


def _instances(pred, prototypes):
    scores = pred[:, 4:8].max(axis=1)
    classes = pred[:, 4:8].argmax(axis=1)
    half = pred[:, 2:4] / 2
    boxes = np.column_stack((pred[:, :2] - half, pred[:, :2] + half))
    keep = nms(boxes, scores, classes)
    h, w = prototypes.shape[-2:]
    logits = (pred[keep, 8:] @ prototypes.reshape(32, -1)).reshape(-1, h, w)
    if not np.isfinite(logits).all():
        raise RuntimeError('non-finite native mask logits')
    limits = np.clip(np.ceil(boxes[keep] / 4), 0, [w, h, w, h]).astype(np.int32)
    for index, mask, (x1, y1, x2, y2) in zip(keep, logits, limits):
        mask[:y1] = mask[y2:] = 0
        mask[:, :x1] = mask[:, x2:] = 0
        binary = cv2.resize(mask, (w * 4, h * 4), interpolation=cv2.INTER_LINEAR) > 0.
        if binary.any():
            yield binary.view(np.uint8), classes[index], scores[index]


def postprocess(outputs, shape, size=SIZE):
    for name, expected in output_shapes(size).items():
        data = outputs[name]
        if data.shape != expected or data.dtype != np.float32 or not np.isfinite(data).all():
            raise RuntimeError(f'invalid native segmentation output: {name}')
    det = outputs['output0'][0]
    selected = det[4:8].max(axis=0) > .15
    instances = (_instances(det[:, selected].T, outputs['output1'])
                 if selected.any() else None)
    return _combine_instances(tuple(NAMES.values()), shape, NAMES, instances, 2, True, size)


class NativeSegmenter:
    input_sizes = INPUT_SIZES

    def __init__(self, path):
        self.size, payload = check_engine(path, native=True, with_size=True)
        self.input_sizes = _engine_inputs(self.size)
        cv2.setNumThreads(1)
        self.graph = TensorRTGraph(payload, (1, 3, *self.size), output_shapes(self.size))
        self.tensor = self.graph.input_tensor
        self.inference_ms = None

    def __call__(self, rgb):
        self.inference_ms = None
        if self.graph is None:
            raise RuntimeError('native TensorRT graph is closed')
        try:
            prepare(rgb, self.tensor)
            start = monotonic_ns()
            outputs = self.graph.infer(self.tensor)
            elapsed = monotonic_ns() - start
            result = postprocess(outputs, rgb.shape[:2], self.size)
            self.inference_ms = elapsed / 1_000_000
            return result
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.graph is not None:
            graph, self.graph = self.graph, None
            graph.close()
