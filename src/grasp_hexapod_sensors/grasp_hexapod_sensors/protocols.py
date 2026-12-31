"""Serial wire formats. Inputs are arbitrary chunks, never assumed to be whole frames."""

from functools import reduce
import math
from operator import xor
import re
import struct
import time

GRAVITY = 9.80665
GGA_QUERY = b"GPGGA 1\r\n"


def modbus_crc(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc.to_bytes(2, "little")


def valid_rtcm(frame):
    """One complete RTCM3 frame per message, including reserved bits and CRC24Q."""
    if len(frame) < 8 or frame[0] != 0xD3 or frame[1] & 0xFC:
        return False
    if len(frame) != int.from_bytes(frame[1:3], "big") + 6:
        return False
    crc = 0
    for byte in frame[:-3]:
        crc ^= byte << 16
        for _ in range(8):
            crc = (crc << 1) ^ (0x1864CFB if crc & 0x800000 else 0)
    return crc == int.from_bytes(frame[-3:], "big")


class LineStream:
    """Drop noise before a frame, retaining only a bounded unfinished suffix."""

    def __init__(self, marker):
        self.marker = marker
        self.buffer = b""
        self.last = None

    def feed(self, chunk, now=None):
        now = time.monotonic() if now is None else now
        if self.last is not None and now - self.last > .2:
            self.buffer = b""
        self.last = now
        *lines, pending = (self.buffer + chunk).split(b"\n")
        self.buffer = pending[-4096:]
        for line in lines:
            start = line.find(self.marker)
            if start >= 0 and len(line) - start <= 4096:
                yield line[start:].removesuffix(b"\r")


def lora_command(line):
    body, sep, check = line.partition(b"*")
    if not sep or check.upper() != f"{sum(body) & 255:02X}".encode():
        return None
    if not re.fullmatch(rb"CMD,HEX,[A-Za-z_]+(?:,[ -~]*)?", body):
        return None
    return body.decode("ascii")


def lora_status(text):
    if not re.fullmatch(r"STA,HEX,[A-Z_]+,-?[0-9]+(?:\.[0-9]+)?,-?[0-9]+(?:\.[0-9]+)?", text):
        return None
    if not all(math.isfinite(float(v)) for v in text.split(",")[-2:]):
        return None
    body = text.encode("ascii")
    return body + f"*{sum(body) & 255:02X}\r\n".encode()


def coordinate(value, hemisphere, latitude):
    pattern = r"[0-9]{4}(?:\.[0-9]+)?" if latitude else r"[0-9]{5}(?:\.[0-9]+)?"
    if (not re.fullmatch(pattern, value) or
            hemisphere not in (("N", "S") if latitude else ("E", "W"))):
        raise ValueError("invalid NMEA coordinate")
    degrees, minutes = divmod(float(value), 100.)
    result = degrees + minutes / 60.
    if minutes >= 60. or result > (90. if latitude else 180.):
        raise ValueError("invalid NMEA coordinate range")
    return -result if hemisphere in ("S", "W") else result


def parse_nmea(line):
    """Return (sentence, UTC seconds, values) after checksum and numeric validation."""
    body, sep, check = line.partition(b"*")
    if not body.startswith(b"$") or not sep or check.upper() != f"{reduce(xor, body[1:], 0):02X}".encode():
        return None
    if not re.fullmatch(rb"\$[A-Z]+,[0-9A-Z.,+-]*", body):
        return None
    fields = body.decode("ascii").split(",")
    if not re.fullmatch(r"(?:[01][0-9]|2[0-3])[0-5][0-9][0-5][0-9](?:\.[0-9]+)?", fields[1]):
        return None
    utc = int(fields[1][:2]) * 3600 + int(fields[1][2:4]) * 60 + float(fields[1][4:])
    try:
        if fields[0] in ("$GNGSTH", "$GPGSTH") and len(fields) == 9:
            # Latitude = north, longitude = east. NavSatFix expects ENU variance.
            north, east, up = map(float, fields[6:9])
            variance = (east * east, north * north, up * up)
            if min(north, east, up) > 0. and all(math.isfinite(v) and v > 0. for v in variance):
                return "GSTH", utc, variance
        if fields[0] in ("$GNGGA", "$GPGGA") and len(fields) >= 14:
            lat = coordinate(fields[2], fields[3], True)
            lon = coordinate(fields[4], fields[5], False)
            altitude = float(fields[9]) + float(fields[11])
            if fields[10] != "M" or fields[12] != "M" or not math.isfinite(altitude):
                return None
            # Keep float solutions distinct from fixed RTK at the navigation gate.
            quality = {"0": -1, "1": 0, "2": 1, "4": 2, "5": 0}.get(fields[6])
            if quality is not None:
                return "GGA", utc, (lat, lon, altitude, quality)
    except ValueError:
        return None
    return None


class BinaryStream:
    """Recognize fixed lengths before waiting for payload. Resync on a bad checksum."""

    def __init__(self, marker, sizes, checksum):
        self.marker, self.sizes, self.checksum = marker, sizes, checksum
        self.buffer = bytearray()

    def feed(self, chunk):
        self.buffer.extend(chunk)
        buf, n = self.buffer, len(self.marker)
        while len(buf) > n:
            start = buf.find(self.marker)
            if start == -1:
                del buf[:len(buf) - n + 1]
                return
            del buf[:start]
            if len(buf) <= n:
                return
            length = self.sizes.get(buf[n])
            if length and len(buf) < length:
                return
            if not length or not self.checksum(buf[:length]):
                del buf[0]
                yield None
                continue
            frame = bytes(buf[:length])
            del buf[:length]
            yield frame


class Encoder:
    def __init__(self, slave=0, start=0, count=2):
        if not 0 <= slave <= 247 or not 0 <= start <= 65535 or count not in (1, 2):
            raise ValueError("invalid encoder query")
        body = struct.pack(">BBHH", slave, 3, start, count)
        self.query = body + modbus_crc(body)
        self.parser = BinaryStream(body[:2], {count * 2: count * 2 + 5},
                                   lambda f: modbus_crc(f[:-2]) == f[-2:])

        self.last = None

    def feed(self, chunk, now=None):
        now = time.monotonic() if now is None else now
        if self.last is not None and now - self.last > .2:
            self.parser.buffer.clear()
        self.last = now
        for frame in self.parser.feed(chunk):
            raw = int.from_bytes(frame[3:-2], "big") if frame else -1
            yield raw if 0 <= raw < 262144 else None


def scale(values, factor):
    return tuple(v * factor for v in values)


def euler_quaternion(roll, pitch, yaw):
    sr, sp, sy = (math.sin(a / 2.) for a in (roll, pitch, yaw))
    cr, cp, cy = (math.cos(a / 2.) for a in (roll, pitch, yaw))
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


class HandsFree:
    """Emit complete (xyzw, rad/s, m/s², raw magnetic field) samples only."""

    def __init__(self, model, normalize=False):
        self.model = model
        self.normalize = normalize
        self.parts = {}
        self.started = None
        if model in ("B6", "B9"):
            self.order = (0x51, 0x52, 0x53) + ((0x54,) if model == "B9" else ())
            self.parser = BinaryStream(b"\x55", dict.fromkeys(self.order, 11),
                                       lambda f: sum(f[:-1]) % 256 == f[-1])
        elif model in ("A9", "TB100"):
            self.order = (0x2C, 0x14) if model == "A9" else (0x44,)
            self.parser = BinaryStream(b"\xaa\x55", {k: k + 5 for k in self.order},
                                       lambda f: modbus_crc(f[2:-2]) == f[-2:])
        else:
            raise ValueError("unknown IMU model")

    def feed(self, chunk, now):
        if self.started is not None and now - self.started > .2:
            self.parts.clear()
            self.parser.buffer.clear()
            self.started = None
        if self.started is None or not (self.parts or self.parser.buffer):
            self.started = now
        for frame in self.parser.feed(chunk):
            if not frame:
                self.parts.clear()
                continue
            tag = frame[len(self.parser.marker)]
            if tag == self.order[0]:
                self.parts.clear()
                self.started = now
            if tag != self.order[len(self.parts)]:
                self.parts.clear()
                continue
            self.parts[tag] = frame
            if len(self.parts) == len(self.order):
                sample = self.decode()
                self.parts.clear()
                if sample is not None:
                    yield sample

    def decode(self):
        if self.model in ("B6", "B9"):
            acc, gyro, angles, *mag = [struct.unpack_from("<3h", f, 2) for f in self.parts.values()]
            q = euler_quaternion(*scale(angles, math.pi / 32768.))
            return (q, scale(gyro, math.radians(2000.) / 32768.),
                    scale(acc, -16. * GRAVITY / 32768.), mag[0] if mag else None)
        if self.model == "A9":
            motion = struct.unpack_from("<9f", self.parts[0x2C], 11)
            rpy = struct.unpack_from("<3f", self.parts[0x14], 11)
            if not all(math.isfinite(v) for v in (*motion, *rpy)):
                return None
            roll, pitch, yaw = scale(rpy, math.pi / 180.)
            acc = motion[3:6]
            norm = math.hypot(*acc) if self.normalize else 1.
            return (euler_quaternion(roll, -pitch, -yaw), motion[:3],
                    scale(acc, GRAVITY / (norm or 1.)), motion[6:])
        frame = self.parts[0x44]
        w, x, y, z = scale(struct.unpack_from("<4i", frame, 19), 1e-7)
        norm = math.hypot(x, y, z, w)
        if abs(norm - 1.) > .01:
            return None
        return (scale((x, y, z, w), 1. / norm),
                scale(struct.unpack_from("<3i", frame, 35), 1e-5),
                scale(struct.unpack_from("<3i", frame, 47), GRAVITY * 1e-5),
                struct.unpack_from("<3h", frame, 59))
