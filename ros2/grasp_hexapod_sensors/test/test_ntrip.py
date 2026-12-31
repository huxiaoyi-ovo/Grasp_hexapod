"""Loopback-only caster and an inherited, test-owned GPS PTY."""

import socket

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from grasp_hexapod_sensors.ntrip import CasterStream, RtcmStream, NtripNode, build_request
from test_protocols import GGA, RTCM
from test_serial import Session

SIM = "/hexapod_sim/caster"
IDENTITY = b"HTTP/1.1 200 OK\r\nContent-Type: gnss/data\r\nTransfer-Encoding: identity\r\n\r\n"
CHUNKED = b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n"
ICY = b"ICY 200 OK\r\n"


@pytest.fixture(autouse=True)
def no_credentials(monkeypatch):
    monkeypatch.delenv("NTRIP_USER", raising=False)
    monkeypatch.delenv("NTRIP_PASSWORD", raising=False)


@pytest.mark.parametrize("head", [IDENTITY, CHUNKED, ICY])
def test_fragmentation_and_crc(head):
    wire = b"noise" + RTCM[:-1] + b"X" + RTCM + RTCM
    if head == CHUNKED:
        wire = b"".join(f"{len(part):x}\r\n".encode() + part + b"\r\n"
                        for part in [wire[:8], wire[8:11], wire[11:]])
    protocol = CasterStream()
    parser = RtcmStream()
    frames = []
    for byte in head + wire:
        for block in protocol.feed(bytes([byte])):
            frames.extend(parser.feed(block))
    assert frames == [RTCM, RTCM]


@pytest.mark.parametrize("response", [
    b"HTTP/1.1 401 Unauthorized\r\n", b"ICY 404 Not Found\r\n", b"SOURCETABLE 200 OK\r\n",
    b"HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n\r\n", b"X" * 2048,
    CHUNKED + b"xyz\r\n", CHUNKED + b"fffff\r\n", CHUNKED + b"1\r\nxxz",
])
def test_reject_error_or_unbounded_response(response):
    with pytest.raises(ValueError):
        list(CasterStream().feed(response + RTCM))


def test_transport_restrictions(monkeypatch):
    assert b"Authorization" not in build_request(SIM, "127.0.0.1", 1234, "M", False)
    for args in [(SIM, "other", 1234, "M", True), ("/field", "other", 1234, "M", False),
                 (SIM, "127.0.0.1", 0, "M", False), (SIM, "127.0.0.1", 1234, "", False),
                 (SIM, "127.0.0.1", 1234, "M\r\n", False)]:
        with pytest.raises(ValueError):
            build_request(*args)
    monkeypatch.setenv("NTRIP_USER", "fixture")
    monkeypatch.setenv("NTRIP_PASSWORD", "fixture")
    with pytest.raises(ValueError):
        build_request(SIM, "127.0.0.1", 1234, "M", False)
    assert b"Authorization: Basic " in build_request("/field", "local.invalid", 1234, "M", True)


def test_disabled_and_remapped():
    rclpy.init(args=[])
    node = NtripNode()
    assert node.worker is None
    node.destroy_node()
    for topic in ("nmea/gga", "nmea/rtcm"):
        with pytest.raises(ValueError, match="outside"):
            NtripNode(namespace=SIM, parameter_overrides=[Parameter("enable_ntrip", value=True)],
                      cli_args=["--ros-args", "-r", topic + ":=/hexapod_sim/other/leak"])
    rclpy.shutdown()


def read_header(sock):
    sock.settimeout(4.)
    request = b""
    while not request.endswith(b"\r\n\r\n"):
        data = sock.recv(2048)
        assert data and len(request) < 4096
        request += data
    assert request.startswith(b"GET /TEST HTTP/1.1\r\n")
    assert b"Authorization" not in request


def test_retry_gga_and_rtcm_to_gps_pty():
    rclpy.init(args=[])
    gps = Session("gps", enable_rtcm=True, ask_period=30.)
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(2)
    server.settimeout(5.)
    params = dict(enable_ntrip=True, host="127.0.0.1", port=server.getsockname()[1],
                  mountpoint="TEST", tls=False, reconnect_s=.1, timeout_s=4., gga_max_age_s=.4)
    client = NtripNode(namespace=gps.probe.get_namespace(),
                       parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    executor = rclpy.get_global_executor()
    executor.add_node(client)
    try:
        first, _ = server.accept()
        with first:
            read_header(first)
            first.sendall(b"HTTP/1.1 401 Unauthorized\r\n\r\n" + RTCM)
        second, _ = server.accept()
        with second:
            read_header(second)
            gps.wait(lambda: client.downlink.get_subscription_count() and b"GPGGA 1" in gps.received)
            gps.spin(.3)
            gps.send(GGA + b"\r\n")
            gps.wait(lambda: client.gga is not None)
            gps.spin(.5)
            second.sendall(CHUNKED)
            gps.spin(.2)
            second.settimeout(.1)
            with pytest.raises(socket.timeout):
                second.recv(1024)
            assert b"\xd3" not in gps.received
            second.settimeout(3.)
            gps.send(GGA + b"\r\n")
            gps.spin(.2)
            assert second.recv(1024) == GGA + b"\r\n"
            client.receive_gga(String(data=GGA.decode()[:-1] + "1"))
            assert client.gga is None
            invalid = RTCM[:-1] + b"x"
            second.sendall(b"a\r\n" + invalid + b"\r\n")
            gps.spin(.15)
            assert b"\xd3" not in gps.received
            second.sendall(b"a\r\n" + RTCM[:3])
            gps.spin(.05)
            second.sendall(RTCM[3:] + b"\r\n")
            gps.wait(lambda: RTCM in gps.received)
            assert gps.received.count(RTCM) == 1
    finally:
        executor.remove_node(client)
        client.destroy_node()
        server.close()
        gps.close()
        rclpy.shutdown()
