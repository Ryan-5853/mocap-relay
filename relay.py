import argparse
import json
import logging
import math
import os
import re
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit


ROOT = Path(__file__).resolve().parent
ALIAS = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}")
STALE_AFTER = 1.0
STREAM_PERIOD = 1 / 60


class Relay:
    def __init__(self, binding_file, sources, reader):
        self.binding_file = binding_file
        self.sources = sources
        self.reader = reader
        self.lock = threading.RLock()
        self.stopping = threading.Event()
        self.stream_slots = threading.BoundedSemaphore(16)
        self.bodies = {}
        self.connected = False
        self.active_source = sources[0]
        self.generation = 0
        self.bindings = self.load_bindings()

    def load_bindings(self):
        try:
            saved = json.loads(self.binding_file.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {}
        bindings = {}
        for alias, data in saved.items():
            if not ALIAS.fullmatch(alias):
                raise ValueError(f"Invalid alias in {self.binding_file}: {alias}")
            bindings[alias] = tracker_key(data)
        return bindings

    @staticmethod
    def target(key):
        return {"tracker": key[0], "sensor": key[1]}

    def change_binding(self, alias, target):
        with self.lock:
            bindings = self.bindings.copy()
            if target is None:
                del bindings[alias]
            else:
                if target not in self.bodies and target not in self.bindings.values():
                    raise KeyError("该刚体尚未被发现")
                bindings[alias] = target
            path = self.binding_file
            with tempfile.NamedTemporaryFile(
                mode="w", encoding="utf-8", dir=path.parent, delete=False
            ) as file:
                temp = Path(file.name)
                try:
                    data = {name: self.target(key) for name, key in bindings.items()}
                    json.dump(data, file, indent=2, ensure_ascii=True, sort_keys=True)
                    file.write("\n")
                    file.flush()
                    os.fsync(file.fileno())
                    os.replace(temp, path)
                finally:
                    temp.unlink(missing_ok=True)
            self.bindings = bindings

    def body(self, key, now, include_stale_pose=False):
        sample = self.bodies.get(key)
        result = dict(self.target(key), status="waiting", pose=None)
        if sample:
            received, generation, pose = sample
            live = (
                self.connected and generation == self.generation
                and now - received <= STALE_AFTER
            )
            result["status"] = "live" if live else "stale"
            if live or include_stale_pose:
                result["pose"] = pose
        return result

    def snapshot(self, include_bodies=False):
        with self.lock:
            now = time.monotonic()
            data = {
                "source": {
                    "configured": self.sources[0],
                    "endpoint": self.active_source,
                    "connected": self.connected,
                },
                "poses": {
                    alias: self.body(key, now) for alias, key in sorted(self.bindings.items())
                },
            }
            if include_bodies:
                keys = sorted(self.bodies.keys() | set(self.bindings.values()))
                data["bodies"] = [self.body(key, now, True) for key in keys]
            return data

    def read_sources(self):
        index = 0
        while not self.stopping.is_set():
            source = self.sources[index]
            with self.lock:
                self.active_source = source
                self.generation += 1
            was_connected = False
            try:
                with subprocess.Popen(
                    [self.reader, source], stdout=subprocess.PIPE
                ) as reader:
                    for line in reader.stdout:
                        if line == b"CONNECTED\n":
                            with self.lock:
                                was_connected = self.connected = True
                            logging.info("VRPN connected to %s", source)
                        elif line.startswith(b"POSE\t"):
                            self.receive(line)
            except OSError:
                logging.exception("Could not start VRPN reader")
            finally:
                with self.lock:
                    self.connected = False
                if was_connected:
                    logging.warning("VRPN disconnected from %s", source)
            index = 0 if was_connected else (index + 1) % len(self.sources)
            self.stopping.wait(1 if index == 0 else 0.1)

    def receive(self, line):
        fields = line.split(b"\t")
        if len(fields) != 11:
            return
        name = bytes.fromhex(fields[1].decode("ascii")).decode("utf-8", "surrogateescape")
        key = (name, int(fields[2]))
        coordinates = list(map(float, fields[4:]))
        if not all(map(math.isfinite, coordinates)):
            return
        pose = {
            "timestamp_us": int(fields[3]),
            "received_at_us": time.time_ns() // 1000,
            "position": coordinates[:3],
            "quaternion": coordinates[3:],
        }
        with self.lock:
            self.bodies[key] = (time.monotonic(), self.generation, pose)


def tracker_key(data):
    if not isinstance(data, dict) or set(data) != {"tracker", "sensor"}:
        raise ValueError("需要 tracker 和 sensor")
    tracker, sensor = data["tracker"], data["sensor"]
    if not isinstance(tracker, str) or not tracker or len(tracker) > 255:
        raise ValueError("tracker 无效")
    if type(sensor) is not int or not 0 <= sensor <= 2147483647:
        raise ValueError("sensor 无效")
    return tracker, sensor


def json_bytes(data):
    return json.dumps(data, separators=(",", ":"), allow_nan=False).encode("utf-8")


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    timeout = 5

    def log_message(self, *_args):
        pass

    @property
    def relay(self):
        return self.server.relay

    def send_content(self, body, content_type, status=200):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, data, status=200):
        self.send_content(json_bytes(data), "application/json; charset=utf-8", status)

    def stream(self):
        relay = self.relay
        if not relay.stream_slots.acquire(blocking=False):
            self.send_json({"error": "实时连接数已达上限"}, 503)
            return
        self.close_connection = True
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache, no-transform")
            self.send_header("X-Accel-Buffering", "no")
            self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(b"retry: 1000\n\n")
            previous = None
            sent_at = 0.0
            while not relay.stopping.is_set():
                data = json_bytes(relay.snapshot())
                now = time.monotonic()
                if data != previous:
                    self.wfile.write(b"data: " + data + b"\n\n")
                    previous, sent_at = data, now
                elif now - sent_at >= 5:
                    self.wfile.write(b": keepalive\n\n")
                    sent_at = now
                relay.stopping.wait(STREAM_PERIOD)
        except (ConnectionError, TimeoutError):
            pass
        finally:
            relay.stream_slots.release()

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            self.send_content(self.server.web_page, "text/html; charset=utf-8")
        elif path in ("/api/v1/state", "/api/v1/poses"):
            self.send_json(self.relay.snapshot(path.endswith("/state")))
        elif path == "/api/v1/stream":
            self.stream()
        elif path.startswith("/api/v1/poses/"):
            alias = unquote(path.removeprefix("/api/v1/poses/"))
            pose = self.relay.snapshot()["poses"].get(alias)
            if pose is None:
                self.send_json({"error": "别名不存在"}, 404)
            else:
                self.send_json(dict(pose, alias=alias))
        else:
            self.send_json({"error": "接口不存在"}, 404)

    def change_binding(self, delete=False):
        # Close after writes, including rejected requests with an unread body.
        self.close_connection = True
        path = urlsplit(self.path).path
        alias = unquote(path.removeprefix("/api/v1/bindings/"))
        if not path.startswith("/api/v1/bindings/") or not ALIAS.fullmatch(alias):
            self.send_json({"error": "别名须为 1–64 个字母、数字、点、下划线或短横线，且以字母或数字开头"}, 400)
            return
        origin = self.headers.get("Origin")
        if origin and origin != "http://" + self.headers.get("Host", ""):
            self.send_json({"error": "请从同一站点修改绑定"}, 403)
            return
        try:
            target = None
            if not delete:
                length = int(self.headers.get("Content-Length", "0"))
                if self.headers.get_content_type() != "application/json" or not 0 < length <= 4096:
                    raise ValueError("需要 application/json 请求体")
                target = tracker_key(json.loads(self.rfile.read(length)))
            self.relay.change_binding(alias, target)
            self.send_json({"alias": alias, "binding": self.relay.target(target) if target else None})
        except ValueError as error:
            self.send_json({"error": str(error)}, 400)
        except KeyError as error:
            self.send_json({"error": error.args[0] if not delete else "别名不存在"}, 404)
        except OSError:
            logging.exception("Could not save bindings")
            self.send_json({"error": "无法保存绑定"}, 500)

    def do_PUT(self):
        self.change_binding()

    def do_DELETE(self):
        self.change_binding(delete=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--listen", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--source", action="append", required=True, help="VRPN host:port, in priority order")
    parser.add_argument("--bindings", type=Path, default=ROOT / "bindings.json")
    parser.add_argument("--reader", type=Path, default=ROOT / "vrpn-reader")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    relay = Relay(args.bindings, args.source, args.reader)
    with ThreadingHTTPServer((args.listen, args.port), Handler) as server:
        server.relay = relay
        server.web_page = (ROOT / "index.html").read_bytes()
        threading.Thread(target=relay.read_sources, daemon=True).start()
        logging.info("Listening on %s:%s", args.listen, server.server_port)
        try:
            server.serve_forever()
        finally:
            relay.stopping.set()


if __name__ == "__main__":
    main()
