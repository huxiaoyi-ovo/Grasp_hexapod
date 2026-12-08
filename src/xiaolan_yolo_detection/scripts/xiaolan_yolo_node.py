#!/usr/bin/env python3
"""Latest-frame YOLO detector with TensorRT GPU and ONNX CPU backends."""
import os
import threading
import time
import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from xiaolan_yolo_detection.msg import XiaolanDetection
from xiaolan_yolo_detection.yolo_core import Letterbox, best_box


def inputs_needed(on_demand, connections):
    """Whether the camera subscription must be held this iteration."""
    return not on_demand or connections > 0


class YoloNode:
    def __init__(self):
        model = os.path.expanduser(rospy.get_param('~model_path'))
        if not os.path.isfile(model):
            raise ValueError('Missing trained one-class model: '+model+'; see docs/YOLO_SETUP.md')
        self.on_demand = bool(rospy.get_param('~on_demand', True))
        self.conf = float(rospy.get_param('~conf_threshold', .5))
        self.hz = float(rospy.get_param('~max_fps', 15.))
        self.max_age = float(rospy.get_param('~max_input_age', .25))
        self.diagnostics_period = float(rospy.get_param('~diagnostics_period_s', 2.))
        size = int(rospy.get_param('~input_size', 416))
        if not 0 < self.conf <= 1 or self.hz <= 0 or self.max_age <= 0 or size <= 0 or self.diagnostics_period <= 0:
            raise ValueError('Invalid inference parameters')
        if int(rospy.get_param('~max_det', 1)) != 1:
            raise ValueError('This single-target node requires max_det=1')
        cv2.setNumThreads(1)
        backend = rospy.get_param('~backend', 'tensorrt')
        if backend == 'tensorrt':
            from xiaolan_yolo_detection.tensorrt_runtime import TensorRTSession
            engine = os.path.expanduser(rospy.get_param('~engine_path'))
            self.session = TensorRTSession(engine, model, size)
            self.infer = self.session.infer
            rospy.loginfo('YOLO backend=TensorRT GPU FP16 engine=%s', engine)
        elif backend == 'onnx':
            import onnxruntime as ort
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = int(rospy.get_param('~intra_op_num_threads', 2))
            opts.inter_op_num_threads = int(rospy.get_param('~inter_op_num_threads', 1))
            if min(opts.intra_op_num_threads, opts.inter_op_num_threads) < 1:
                raise ValueError('ORT thread counts must be >=1')
            opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
            opts.add_session_config_entry('session.intra_op.allow_spinning', '0')
            opts.add_session_config_entry('session.inter_op.allow_spinning', '0')
            opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            self.session = ort.InferenceSession(model, sess_options=opts, providers=['CPUExecutionProvider'])
            inp = self.session.get_inputs()
            if len(inp) != 1 or inp[0].shape != [1, 3, size, size] or inp[0].type != 'tensor(float)':
                raise ValueError('Export static FP32 batch=1 model at configured input_size')
            if len(self.session.get_outputs()) != 1:
                raise ValueError('Expected detection-only raw output, not segmentation/end-to-end')
            self.input_name = inp[0].name
            self.infer = lambda tensor: self.session.run(None, {self.input_name: tensor})[0]
            rospy.loginfo('YOLO backend=ONNX Runtime CPU')
        else:
            raise ValueError('backend must be tensorrt or onnx')
        self.pre = Letterbox(size)
        self.pre.tensor.fill(0)
        warm = self.infer(self.pre.tensor)
        best_box(warm, (1, 1, 0, 0, size, size), self.conf)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.latest = None
        self.counter = 0
        self.consumed_counter = 0
        self.received = 0
        self.overwritten = 0
        self.pub = rospy.Publisher(rospy.get_param('~detection_topic', '/xiaolan/detection'), XiaolanDetection, queue_size=1)
        self.sub = None if self.on_demand else self._make_sub()

    def _make_sub(self):
        return rospy.Subscriber(rospy.get_param('~rgb_topic', '/camera/color/image_raw'), Image,
                                self.callback, queue_size=1, buff_size=2**24)

    def callback(self, msg):
        with self.lock:
            self.counter += 1
            self.received += 1
            if self.latest is not None and self.latest[0] > self.consumed_counter:
                self.overwritten += 1
            self.latest = (self.counter, msg, time.monotonic())

    def run(self):
        last = -1
        count, invalid, received_start, overwritten_start, infer_total, log_time = 0, 0, 0, 0, 0., time.monotonic()
        while not rospy.is_shutdown():
            needed = inputs_needed(self.on_demand, self.pub.get_num_connections())
            if needed and self.sub is None:
                self.sub = self._make_sub()
            elif not needed and self.sub is not None:
                self.sub.unregister()
                self.sub = None
                with self.lock:
                    self.latest = None
            if not needed:
                time.sleep(.05)
                continue
            started = time.monotonic()
            with self.lock:
                current = self.latest
                if current is not None and current[0] != last:
                    self.consumed_counter = current[0]
            if current is None or current[0] == last:
                time.sleep(.005)
                continue
            last, msg, received = current
            out = XiaolanDetection(header=msg.header, image_width=msg.width, image_height=msg.height)
            try:
                age = (rospy.Time.now()-msg.header.stamp).to_sec()
                if msg.header.stamp.to_nsec() == 0 or age < -.05 or age > self.max_age or started-received > self.max_age:
                    raise ValueError('STALE_OR_INVALID_RGB_TIMESTAMP age_s=%.3f local_wait_s=%.3f' %
                                     (age, started-received))
                if msg.encoding == 'rgb8':
                    # Zero-copy view; RGB is already the target channel order.
                    rgb = self.bridge.imgmsg_to_cv2(msg, 'passthrough')
                else:
                    rgb = self.bridge.imgmsg_to_cv2(msg, 'rgb8')
                tensor, mapping = self.pre.prepare(rgb)
                t0 = time.monotonic()
                raw = self.infer(tensor)
                out.inference_ms = (time.monotonic()-t0)*1000
                infer_total += out.inference_ms
                box = best_box(raw, mapping, self.conf)
                out.reason = 'NO_DETECTION'
                if box:
                    out.bbox_x, out.bbox_y, out.bbox_width, out.bbox_height, out.confidence = box
                    out.center_u = out.bbox_x+(out.bbox_width-1)//2
                    out.center_v = out.bbox_y+(out.bbox_height-1)//2
                    out.detected, out.reason = True, 'DETECTED'
            except Exception as error:
                out.reason = str(error)
                rospy.logwarn_throttle(2., 'YOLO: %s', error)
            self.pub.publish(out)
            if out.inference_ms > 0:
                count += 1
            else:
                invalid += 1
            elapsed = time.monotonic()-log_time
            if elapsed >= self.diagnostics_period:
                with self.lock:
                    received_now = self.received
                    overwritten_now = self.overwritten
                rospy.loginfo('YOLO rgb_hz=%.1f infer_hz=%.1f publish_hz=%.1f inference_ms_last=%.1f avg=%.1f invalid_outputs=%d overwritten=%d reason=%s',
                              (received_now-received_start)/elapsed, count/elapsed, (count+invalid)/elapsed,
                              out.inference_ms, infer_total/max(count, 1), invalid, overwritten_now-overwritten_start, out.reason)
                count, invalid, received_start, overwritten_start, infer_total, log_time = 0, 0, received_now, overwritten_now, 0., time.monotonic()
            time.sleep(max(0., 1/self.hz-(time.monotonic()-started)))


if __name__ == '__main__':
    rospy.init_node('xiaolan_yolo_node')
    try:
        YoloNode().run()
    except Exception as error:
        rospy.logfatal('Cannot start YOLO: %s', error)
        raise
