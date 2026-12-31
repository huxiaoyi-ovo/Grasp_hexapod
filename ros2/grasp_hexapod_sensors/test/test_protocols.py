import math
import os
import pty
import struct

import pytest
from grasp_hexapod_sensors.protocols import (
    Encoder, GRAVITY, HandsFree, LineStream, lora_command, lora_status, modbus_crc,
    parse_nmea, valid_rtcm,
)
from grasp_hexapod_sensors.serial_nodes import checked_device

GGA = b"$GNGGA,120045.0,3000.000,N,11800.000,E,4,12,0.8,8.0,M,2.0,M,,*7F"
GST = b"$GNGSTH,120045.0,1.0,0.03,0.03,0,0.02,0.03,0.04*19"
RTCM = bytes.fromhex("d300043ed0000183f6d4")
LORA = b"CMD,HEX,RELEASE,NOW*32"
ENC = bytes.fromhex("00 03 04 00 01 5F CF C2 97")


def nmea(text):
    ck = 0
    for b in text[1:]:
        ck ^= b
    return text + f"*{ck:02X}".encode()


def handsfree_frame(payload):
    body = bytes([len(payload) + 4]) + bytes(4) + payload
    return b"\xaa\x55" + body + modbus_crc(body)


def imu_bytes(model):
    if model == "TB100":
        raw = bytearray(64)
        struct.pack_into("<4i", raw, 12, 10_000_000, 0, 0, 0)
        struct.pack_into("<3i", raw, 28, 100000, 0, 0)
        struct.pack_into("<3i", raw, 40, 0, 0, 100000)
        struct.pack_into("<3h", raw, 52, 5, -6, 7)
        return handsfree_frame(raw)
    if model == "A9":
        motion = struct.pack("<10f", 0., 1., 0., 0., 0., 0., 1., 5., -6., 7.)
        return handsfree_frame(motion) + handsfree_frame(struct.pack("<4f", 0., 0., 0., 90.))
    result = b""
    for tag, values in [(0x51, (0, 0, -2048)), (0x52, (16384, 0, 0)),
                        (0x53, (0, 0, 16384)), (0x54, (5, -6, 7))]:
        if tag == 0x54 and model == "B6":
            continue
        body = struct.pack("<BB4h", 0x55, tag, *values, 0)
        result += body + bytes([sum(body) % 256])
    return result


def test_line_checks():
    parser = LineStream(b"CMD,")
    assert list(parser.feed(b"x" * 5000 + LORA[:6])) == []
    assert list(parser.feed(LORA[6:] + b"\r\n" + LORA + b"\n")) == [LORA, LORA]
    assert lora_command(LORA) == "CMD,HEX,RELEASE,NOW"
    assert lora_command(LORA[:-1] + b"7") is None
    assert lora_command(LORA[:-3]) is None
    assert lora_status("STA,HEX,DONE,3.00,-2.00") == b"STA,HEX,DONE,3.00,-2.00*51\r\n"
    assert lora_status("STA,HEX,DONE,0,0\nCMD,HEX,RELEASE,NOW") is None


def test_nmea():
    assert parse_nmea(GGA)[2] == (30., 118., 10., 2)
    assert parse_nmea(GST)[2] == pytest.approx((.0009, .0004, .0016))
    body = GGA.split(b"*")[0]
    assert parse_nmea(nmea(body.replace(b",4,", b",5,")))[2][-1] == 0
    assert parse_nmea(nmea(body.replace(b",E,", b",W,")))[2][1] == -118.
    assert not parse_nmea(GGA[:-1] + b"A")
    assert not parse_nmea(body)
    for invalid in (body.replace(b",N,", b",Q,"), body.replace(b"3000", b"3060"),
                    body.replace(b",8.0,", b",NAN,"), body.replace(b"120045", b"240045"),
                    GST.split(b"*")[0].replace(b"0.03", b"-0.03")):
        assert not parse_nmea(nmea(invalid))


def test_rtcm():
    assert valid_rtcm(RTCM)
    for frame in (RTCM + RTCM, RTCM[1:], RTCM[:-1], RTCM[:-1] + b"x", b"", b"\xd3\xff" + RTCM[2:]):
        assert not valid_rtcm(frame)


def test_encoder():
    parser = Encoder()
    assert parser.query.hex() == "000300000002c5da"
    assert list(parser.feed(b"noise\x00" + ENC[:3])) == []
    assert list(parser.feed(ENC[3:] + ENC)) == [90063, 90063]
    assert list(parser.feed(ENC[:-1] + b"0" + ENC)) == [None, 90063]
    out_of_range = bytes.fromhex("00030400040000")
    assert list(parser.feed(out_of_range + modbus_crc(out_of_range))) == [None]


@pytest.mark.parametrize("model", ["B6", "B9", "A9", "TB100"])
def test_imu(model):
    decoder = HandsFree(model)
    frame = imu_bytes(model)
    bad = frame[:-1] + bytes([frame[-1] ^ 1])
    assert not list(decoder.feed(b"noise" + bad, 1.))
    samples = []
    for b in frame:
        samples.extend(decoder.feed(bytes([b]), 2.))
    assert len(samples) == 1
    q, gyro, acc, raw = samples[0]
    assert math.hypot(*q) == pytest.approx(1.)
    assert q[2] == pytest.approx({"A9": -1., "TB100": 0.}.get(model, 1.) / math.sqrt(2.))
    assert gyro[0] == pytest.approx(math.radians(1000.) if model.startswith("B") else 1.)
    assert acc[2] == pytest.approx(GRAVITY)
    assert raw == (None if model == "B6" else (5, -6, 7))
    assert len(list(decoder.feed(frame * 2, 3.))) == 2
    assert not list(decoder.feed(frame[:10], 4.))
    assert not list(decoder.feed(frame[10:], 5.))
    assert len(list(decoder.feed(frame, 6.))) == 1


def test_serial_device_isolation():
    master, slave = pty.openpty()
    other_master, other_slave = pty.openpty()
    port = os.ttyname(slave)
    ns = "/hexapod_sim/test"
    assert checked_device(ns, port, False, master) == port
    for args in ((ns, "", False, master), (ns, port, True, master), (ns, port, False, -1),
                 (ns, port, False, other_master), ("/field", port, False, -1),
                 ("/field", port, True, -1), ("/", port, True, -1)):
        with pytest.raises(ValueError):
            checked_device(*args)
    for fd in (master, slave, other_master, other_slave):
        os.close(fd)


def test_delayed_serial_fragments_are_discarded():
    for marker, line in [(b"CMD,", LORA), (b"$", GGA)]:
        parser = LineStream(marker)
        assert not list(parser.feed(line[:8], now=1.))
        assert not list(parser.feed(line[8:] + b"\r\n", now=2.))
        assert list(parser.feed(line + b"\r\n", now=2.1)) == [line]
    parser = Encoder()
    assert not list(parser.feed(ENC[:4], now=1.))
    assert not list(parser.feed(ENC[4:], now=2.))
    assert list(parser.feed(ENC, now=2.1)) == [90063]
