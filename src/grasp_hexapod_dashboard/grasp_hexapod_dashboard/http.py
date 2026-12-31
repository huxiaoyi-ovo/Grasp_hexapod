"""Loopback HTTP API with an explicit resource and command allowlist."""
from concurrent.futures import TimeoutError
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
from urllib.parse import urlsplit

from ament_index_python.packages import get_package_share_directory

STATIC = Path(get_package_share_directory("grasp_hexapod_dashboard")) / "static"
FILES = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
         "/app.css": ("app.css", "text/css")}
CHOICES = {
    "mode": ("home", "release", "walk", "spin_search", "approach", "climb", "dock"),
    "grip": ("open", "clamp"),
    "lora": ("RECOVER", "RELEASE", "DEPLOY", "HOIST_DONE", "HOME", "PAUSE", "RESUME", "ABORT"),
    "sim": ("landed", "not_landed", "encoder_off", "encoder_on", "rtk_bad", "rtk_ok",
            "front_off", "front_on", "dock_off", "dock_on", "lock"),
    "stop": ("ABORT",),
}


def unique(pairs):
    values = dict(pairs)
    if len(values) != len(pairs):
        raise ValueError("duplicate key")
    return values


def command(data):
    obj = json.loads(data.decode("utf8"), object_pairs_hook=unique)
    if not isinstance(obj, dict) or set(obj) != {"kind", "value"}:
        raise ValueError("command shape")
    k, v = obj["kind"], obj["value"]
    if k == "joy":
        if not isinstance(v, dict) or set(v) != {"axes", "buttons"}:
            raise ValueError("joy shape")
        a, b = v["axes"], v["buttons"]
        if not (isinstance(a, list) and len(a) == 4
                and all(type(x) in (int, float) and -1 <= x <= 1 and math.isfinite(x) for x in a)
                and a[2] == 0 and isinstance(b, list) and len(b) == 5
                and all(type(x) is int and x in (0, 1) for x in b) and sum(b) <= 1):
            raise ValueError("joy values")
    elif not isinstance(k, str) or not isinstance(v, str) or v not in CHOICES.get(k, ()):
        raise ValueError("unknown command")
    return k, v


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(2.)

    def log_message(self, *_):
        pass

    def send(self, status, data, mime="application/json"):
        if not isinstance(data, bytes):
            data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'; object-src 'none'")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(data)

    def host(self):
        return self.headers.get_all("Host") == [self.server.authority]

    def do_GET(self):
        if not self.host():
            return self.send(403, {"error": "仅允许本机访问"})
        key = urlsplit(self.path).path
        if key in FILES:
            name, mime = FILES[key]
            return self.send(200, (STATIC / name).read_bytes(), mime + "; charset=utf-8")
        if key == "/api/state":
            return self.send(200, self.server.backend.snapshot())
        if key in ("/camera/front.jpg", "/camera/dock.jpg"):
            image = self.server.backend.image(key.split("/")[-1][:-4])
            if image:
                return self.send(200, image, "image/jpeg")
        return self.send(404, {"error": "资源不可用"})

    def do_POST(self):
        if not self.host() or self.headers.get_all("Origin") != ["http://" + self.server.authority]:
            return self.send(403, {"error": "仅允许本机同源请求"})
        if self.path != "/api/command":
            return self.send(404, {"error": "资源不可用"})
        lengths = self.headers.get_all("Content-Length", [])
        types = self.headers.get_all("Content-Type", [])
        if (len(types) != 1 or types[0].lower() not in ("application/json", "application/json; charset=utf-8")
                or "Transfer-Encoding" in self.headers):
            return self.send(415, {"error": "仅支持 JSON"})
        if len(lengths) != 1 or not lengths[0].isascii() or not lengths[0].isdigit() or len(lengths[0]) > 4:
            return self.send(400, {"error": "请求长度无效"})
        size = int(lengths[0])
        if not 0 < size <= 1024:
            return self.send(413, {"error": "请求过大或为空"})
        try:
            data = self.rfile.read(size)
            if len(data) != size:
                raise ValueError("short read")
            kind, value = command(data)
        except (ValueError, RecursionError, OSError):
            return self.send(400, {"error": "指令格式或数值无效"})
        try:
            status, result = self.server.backend.submit(kind, value)
        except TimeoutError:
            return self.send(503, {"error": "控制器响应超时"})
        return self.send(status, result)


class Server(ThreadingHTTPServer):
    def __init__(self, backend, port):
        super().__init__(("127.0.0.1", port), Handler)
        self.authority = "127.0.0.1:" + str(self.server_port)
        self.backend = backend
