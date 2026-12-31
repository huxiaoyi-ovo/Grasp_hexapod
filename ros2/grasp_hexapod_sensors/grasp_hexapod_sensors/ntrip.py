"""Optional NTRIP transport. ROS callbacks never block on a caster connection."""

import asyncio
import base64
from collections import deque
import os
import re
import ssl
from threading import Thread, Event
import time

from std_msgs.msg import String, UInt8MultiArray
from .common import SensorNode, positive, simulated
from .protocols import parse_nmea, valid_rtcm

GGA = "nmea/gga"
RTCM = "nmea/rtcm"


def build_request(ns, host, port, mountpoint, tls):
    if (not re.fullmatch(r"[a-zA-Z0-9.-]{1,253}", host) or not 1 <= port <= 65535
            or not re.fullmatch(r"/?[a-zA-Z0-9_~-][a-zA-Z0-9_.~-]{0,127}", mountpoint)):
        raise ValueError("explicit NTRIP host, port and mountpoint are required")
    user = os.environ.get("NTRIP_USER", "")
    password = os.environ.get("NTRIP_PASSWORD", "")
    if bool(user) != bool(password) or ":" in user or len(user) + len(password) > 1024:
        raise ValueError("invalid NTRIP credential configuration")
    if simulated(ns) and host != "127.0.0.1":
        raise ValueError("simulation NTRIP is loopback-only")
    if not tls and (host != "127.0.0.1" or user or password):
        raise ValueError("plaintext NTRIP requires unauthenticated loopback")
    request = (f"GET /{mountpoint.lstrip('/')} HTTP/1.1\r\nHost: {host}:{port}\r\n"
               "User-Agent: NTRIP Hexapod/2.0\r\nNtrip-Version: Ntrip/2.0\r\n"
               "Accept: */*\r\nConnection: close\r\n").encode("ascii")
    if user:
        auth = base64.b64encode((user + ":" + password).encode())
        request += b"Authorization: Basic " + auth + b"\r\n"
    return request + b"\r\n"


class CasterStream:
    """Parse ICY raw streams or HTTP identity/chunked transfer in bounded blocks."""

    def __init__(self):
        self.buffer = bytearray()
        self.state = "status"
        self.headers = {}
        self.size = 0

    def feed(self, block):
        self.buffer.extend(block)
        buf = self.buffer
        while buf:
            if self.state == "raw":
                yield bytes(buf)
                buf.clear()
                return
            if self.state == "chunk":
                if len(buf) < self.size + 2:
                    return
                if buf[self.size:self.size + 2] != b"\r\n":
                    raise ValueError("invalid chunk terminator")
                yield bytes(buf[:self.size])
                del buf[:self.size + 2]
                self.state = "size"
                continue
            end = buf.find(b"\r\n")
            if end > 1024 or (end < 0 and len(buf) > 1025):
                raise ValueError("oversize caster header")
            if end < 0:
                return
            line = bytes(buf[:end])
            del buf[:end + 2]
            if self.state == "status":
                if line == b"ICY 200 OK":
                    self.state = "raw"
                elif re.fullmatch(rb"HTTP/1\.[01] 200(?: [ -~]*)?", line):
                    self.state = "header"
                else:
                    raise ValueError("caster rejected request")
            elif self.state == "header" and line:
                key, colon, value = line.lower().partition(b":")
                if (not colon or not re.fullmatch(rb"[a-z0-9-]+", key)
                        or key in self.headers or len(self.headers) >= 32):
                    raise ValueError("invalid caster headers")
                self.headers[key] = value.strip()
            elif self.state == "header":
                encoding = self.headers.get(b"transfer-encoding", b"identity")
                content = self.headers.get(b"content-type", b"")
                if (encoding not in (b"identity", b"chunked")
                        or self.headers.get(b"content-encoding", b"identity") != b"identity"
                        or b"sourcetable" in content or b"text/" in content
                        or (encoding == b"chunked" and b"content-length" in self.headers)):
                    raise ValueError("unsupported caster payload")
                self.state = "size" if encoding == b"chunked" else "raw"
            else:
                token = line.split(b";", 1)[0]
                if not re.fullmatch(rb"[0-9a-fA-F]{1,8}", token):
                    raise ValueError("invalid chunk length")
                self.size = int(token, 16)
                if self.size == 0:
                    raise EOFError
                if self.size > 65536:
                    raise ValueError("oversize caster chunk")
                self.state = "chunk"


class RtcmStream:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        buf = self.buffer
        buf.extend(data)
        while len(buf) >= 3:
            index = buf.find(b"\xd3")
            if index < 0:
                buf.clear()
                return
            del buf[:index]
            if len(buf) < 3:
                return
            size = int.from_bytes(buf[1:3], "big") + 6
            if not 8 <= size <= 1029:
                del buf[0]
                continue
            if len(buf) < size:
                return
            frame = bytes(buf[:size])
            if valid_rtcm(frame):
                del buf[:size]
                yield frame
            else:
                del buf[0]


class NtripNode(SensorNode):
    def __init__(self, **kwargs):
        super().__init__("ntrip_node", **kwargs)
        self.worker = None
        if not self.declare_parameter("enable_ntrip", False).value:
            self.get_logger().info("NTRIP disabled")
            return
        if self.get_namespace() == "/":
            raise ValueError("NTRIP needs a dedicated namespace")
        self.check_topics((GGA, RTCM))
        self.host = self.declare_parameter("host", "").value
        self.port_number = self.declare_parameter("port", 0).value
        mount = self.declare_parameter("mountpoint", "").value
        tls = self.declare_parameter("tls", True).value
        self.request = build_request(self.get_namespace(), self.host, self.port_number, mount, tls)
        self.tls = ssl.create_default_context() if tls else None
        self.timeout = positive(self.declare_parameter("timeout_s", 5.).value, "timeout_s")
        self.reconnect = positive(self.declare_parameter("reconnect_s", 1.).value, "reconnect_s")
        self.max_age = positive(self.declare_parameter("gga_max_age_s", 1.).value, "gga_max_age_s")
        self.gga = None
        self.frames = deque(maxlen=64)
        self.stopping = Event()
        self.downlink = self.create_publisher(UInt8MultiArray, RTCM, 10)
        self.create_subscription(String, GGA, self.receive_gga, 1)
        self.create_timer(.02, self.publish_frames, clock=self.steady)
        self.worker = Thread(target=self.serve, daemon=True)
        self.worker.start()

    def receive_gga(self, msg):
        self.gga = None
        if len(msg.data) > 256 or not msg.data.isascii():
            return
        line = msg.data.encode("ascii")
        parsed = parse_nmea(line)
        if parsed and parsed[0] == "GGA" and parsed[2][-1] >= 0:
            self.gga = time.monotonic(), line + b"\r\n"

    def publish_frames(self):
        for _ in range(min(16, len(self.frames))):
            received, frame = self.frames.popleft()
            if time.monotonic() - received <= self.timeout:
                self.downlink.publish(UInt8MultiArray(data=list(frame)))

    def serve(self):
        while not self.stopping.is_set():
            try:
                asyncio.run(self.session())
            except (OSError, EOFError, ValueError, asyncio.TimeoutError):
                if not self.stopping.is_set():
                    self.get_logger().warning("NTRIP connection unavailable or stream invalid, retrying",
                                              throttle_duration_sec=5.)
            self.stopping.wait(self.reconnect)

    async def session(self):
        reader, writer = await asyncio.wait_for(
            asyncio.open_connection(self.host, self.port_number, ssl=self.tls, limit=65536),
            timeout=self.timeout)
        try:
            writer.write(self.request)
            await asyncio.wait_for(writer.drain(), self.timeout)
            protocol, parser = CasterStream(), RtcmStream()
            last_frame = time.monotonic()
            sent = None
            while not self.stopping.is_set():
                now = time.monotonic()
                if now - last_frame > self.timeout:
                    raise asyncio.TimeoutError
                position = self.gga
                if (protocol.state not in ("status", "header") and position is not None
                        and position != sent and now - position[0] <= self.max_age):
                    writer.write(position[1])
                    await asyncio.wait_for(writer.drain(), self.timeout)
                    sent = position
                try:
                    data = await asyncio.wait_for(reader.read(4096), min(.1, self.timeout))
                except asyncio.TimeoutError:
                    continue
                if not data:
                    return
                for body in protocol.feed(data):
                    for frame in parser.feed(body):
                        last_frame = time.monotonic()
                        self.frames.append((last_frame, frame))
        finally:
            writer.close()
            await asyncio.wait_for(writer.wait_closed(), self.timeout)

    def destroy_node(self):
        if self.worker:
            self.stopping.set()
            self.worker.join(timeout=.5)
        return super().destroy_node()
