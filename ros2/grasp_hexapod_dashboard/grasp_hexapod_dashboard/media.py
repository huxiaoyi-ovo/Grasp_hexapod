"""Coalesce camera samples on the ROS thread, compress on a dedicated worker."""
import os
from pathlib import Path
import threading
import time

import cv2
import numpy as np

FORMATS = {"rgb8": 3, "bgr8": 3, "mono8": 1}


def jpeg(msg):
    channels = FORMATS.get(msg.encoding, 0)
    if not (channels and 0 < msg.width <= 4096 and 0 < msg.height <= 3072
            and msg.width * channels <= msg.step <= 16384 and len(msg.data) == msg.height * msg.step):
        return None
    raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    frame = raw[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
    if msg.encoding == "rgb8":
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    if msg.width > 640:
        frame = cv2.resize(frame, (640, max(1, round(msg.height * 640 / msg.width))),
                           interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 76])
    return buf.tobytes() if ok else None


class Media:
    def __init__(self):
        self.raw, self.frames, self.system = {}, {}, {}
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.previous = None

    def capture(self, camera, msg):
        self.raw[camera] = (time.monotonic(), msg)

    def image(self, camera):
        at, data = self.frames.get(camera, (0., None))
        return data if time.monotonic() - at <= 1. else None

    def monitor(self):
        values = [int(x) for x in Path("/proc/stat").read_text().splitlines()[0].split()[1:9]]
        total, idle = sum(values), sum(values[3:5])
        cpu = None
        if self.previous:
            dt = total - self.previous[0]
            cpu = round(100 * (1 - (idle - self.previous[1]) / max(dt, 1)), 1)
        self.previous = total, idle
        memory = {line.split(":")[0]: int(line.split()[1])
                  for line in Path("/proc/meminfo").read_text().splitlines()}
        self.system = dict(cpu=cpu, memory=round(100*(1-memory["MemAvailable"]/memory["MemTotal"]), 1),
                           load=round(os.getloadavg()[0], 2))

    def loop(self):
        sample = 0.
        while not self.stop.wait(.25):
            for name in ("front", "dock"):
                item = self.raw.pop(name, None)
                if item:
                    try:
                        self.frames[name] = (item[0], jpeg(item[1]))
                    except (cv2.error, ValueError):
                        self.frames.pop(name, None)
            if time.monotonic() - sample >= 1.:
                sample = time.monotonic()
                try:
                    self.monitor()
                except (KeyError, ValueError, OSError):
                    self.system = {}
