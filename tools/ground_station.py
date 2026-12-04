"""Local ground station: UDP robot link and a stdlib browser HUD.

Listens on 127.0.0.1:8765. Robot telemetry arrives on UDP 47800 and commands
leave toward UDP 47801. No third-party packages.
"""
import argparse
from collections import deque
import json
import math
import socket
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
from embedded_protocol import (
    FrameDecoder, MSG_CAMERA_CHUNK, MSG_COMMAND_VEL, MSG_FAULT_INJECT,
    MSG_HEARTBEAT, MSG_MISSION_CTRL, MSG_MORPH_REQ, MSG_TELEMETRY_SUMMARY,
    pack_fault, pack_heartbeat, pack_mission, pack_morph, pack_velocity, parse_camera_chunk,
)

HTML = ROOT / "tools" / "ground_station_ui.html"


class Hub:
    def __init__(self, host, robot_port, gcs_port):
        self.robot = (host, int(robot_port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            try:
                self.sock.ioctl(socket.SIO_UDP_CONNRESET, False)
            except OSError:
                pass
        self.sock.bind((host, int(gcs_port)))
        self.sock.settimeout(0.04)
        self.decoder = FrameDecoder()
        self.lock = threading.Lock()
        self.state = {}
        self.history = deque(maxlen=150)
        self.last_rx_monotonic = None
        self.png = b""
        self.chunks = {}
        self.seqs = {}
        self.last_vel = (0.0, 0.0, 0.0)
        self.stop = False

    def close(self):
        self.stop = True
        try:
            self.sock.close()
        except OSError:
            pass

    def _seq(self, msg_id):
        value = self.seqs.get(msg_id, 1)
        self.seqs[msg_id] = (value + 1) & 0xFFFF
        return value

    def send(self, frame):
        self.sock.sendto(frame, self.robot)

    def command(self, body):
        if "vel" in body:
            vx, vy, wz = (list(body["vel"]) + [0, 0, 0])[:3]
            self.last_vel = (float(vx), float(vy), float(wz))
            self.send(pack_velocity(self._seq(MSG_COMMAND_VEL), *self.last_vel))
        if body.get("morph"):
            self.last_vel = (0.0, 0.0, 0.0)
            self.send(pack_velocity(self._seq(MSG_COMMAND_VEL), 0.0, 0.0, 0.0))
            self.send(pack_morph(self._seq(MSG_MORPH_REQ), str(body["morph"])))
        if body.get("fault"):
            self.send(pack_fault(self._seq(MSG_FAULT_INJECT), str(body["fault"]), bool(body.get("enable", True))))
        if body.get("mission"):
            self.last_vel = (0.0, 0.0, 0.0)
            self.send(pack_mission(self._seq(MSG_MISSION_CTRL), str(body["mission"])))
        if body.get("stop"):
            self.last_vel = (0.0, 0.0, 0.0)
            self.send(pack_velocity(self._seq(MSG_COMMAND_VEL), 0.0, 0.0, 0.0))
            self.send(pack_mission(self._seq(MSG_MISSION_CTRL), "estop"))

    def _on_frame(self, msg_id, payload):
        if msg_id == MSG_TELEMETRY_SUMMARY:
            try:
                state = json.loads(payload.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                return
            with self.lock:
                self.last_rx_monotonic = time.monotonic()
                state["link_crc_failures"] = self.decoder.crc_failures
                state["link_dropped"] = self.decoder.dropped
                t_val = state.get("t")
                if t_val is not None:
                    t_num = float(t_val)
                    if self.history and t_num + 0.05 < self.history[-1][0]:
                        self.history.clear()
                    emb = state.get("embedded") or {}
                    tim = emb.get("timing") or {}
                    vel = state.get("velocity") or [0.0, 0.0, 0.0]
                    speed = math.hypot(float(vel[0]), float(vel[1])) if len(vel) >= 2 else 0.0
                    self.history.append([
                        round(t_num, 2),
                        round(float(emb.get("power_w") or 0.0), 2),
                        round(speed, 3),
                        round(float(tim.get("max_ms") or 0.0), 2),
                        round(float(tim.get("jitter_ms") or 0.0), 2),
                        round(float(emb.get("soc") if emb.get("soc") is not None else 1.0) * 100.0, 1),
                    ])
                self.state = state
        elif msg_id == MSG_CAMERA_CHUNK and len(payload) >= 10:
            frame_id, index, count, total, piece = parse_camera_chunk(payload)
            with self.lock:
                bucket = self.chunks.setdefault(frame_id, {})
                bucket[index] = piece
                if len(bucket) >= count:
                    blob = b"".join(bucket.get(i, b"") for i in range(count))
                    if len(blob) == total and blob.startswith(b"\x89PNG"):
                        self.png = blob
                    self.chunks.pop(frame_id, None)
                if len(self.chunks) > 6:
                    self.chunks.clear()

    def loop(self):
        last_tx = 0.0
        while not self.stop:
            data = None
            try:
                data, _addr = self.sock.recvfrom(65535)
            except (socket.timeout, ConnectionResetError):
                pass
            except OSError:
                if self.stop:
                    break
                continue
            if data:
                for msg_id, _seq, payload in self.decoder.feed(data):
                    self._on_frame(msg_id, payload)
            now = time.monotonic()
            if now - last_tx >= 0.05:
                last_tx = now
                try:
                    self.send(pack_velocity(self._seq(MSG_COMMAND_VEL), *self.last_vel))
                    self.send(pack_heartbeat(self._seq(MSG_HEARTBEAT), int(now * 1000) & 0xFFFFFFFF))
                except ConnectionResetError:
                    pass
                except OSError:
                    if self.stop:
                        break


def make_handler(hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _send(self, code, body, content_type):
            data = body if isinstance(body, bytes) else body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self._send(200, HTML.read_text(encoding="utf-8"), "text/html; charset=utf-8")
            elif path == "/api/state":
                with hub.lock:
                    snapshot = dict(hub.state)
                    snapshot["link_online"] = (
                        hub.last_rx_monotonic is not None
                        and (time.monotonic() - hub.last_rx_monotonic) < 1.0
                    )
                    snapshot["history"] = list(hub.history)
                    payload = json.dumps(snapshot).encode("utf-8")
                self._send(200, payload, "application/json")
            elif path == "/api/camera.png":
                with hub.lock:
                    png = hub.png
                if not png:
                    png = (
                        b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01"
                        b"\x08\x02\x00\x00\x00\x90wS\xde\x00\x00\x00\x0cIDAT\x08\xd7c\xf8\xcf\xc0"
                        b"\x00\x00\x00\x03\x00\x01\x00\x05\xfe\x02\xfe\x00\x00\x00\x00IEND\xaeB`\x82"
                    )
                self._send(200, png, "image/png")
            else:
                self._send(404, b"not found", "text/plain")

        def do_POST(self):
            if self.path.split("?", 1)[0] != "/api/command":
                self._send(404, b"not found", "text/plain")
                return
            length = int(self.headers.get("Content-Length", "0") or 0)
            raw = self.rfile.read(length) if length else b"{}"
            try:
                body = json.loads(raw.decode("utf-8") or "{}")
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send(400, b"bad json", "text/plain")
                return
            try:
                hub.command(body)
            except (ValueError, OSError) as exc:
                self._send(400, str(exc).encode("utf-8"), "text/plain")
                return
            self._send(200, b'{"ok":true}', "application/json")

    return Handler


def http_alive(host, port, timeout=0.3):
    try:
        with socket.create_connection((host, int(port)), timeout):
            return True
    except OSError:
        return False


def main():
    morph = json.loads((ROOT / "config_morph.json").read_text(encoding="utf-8"))
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default=morph["udp"]["host"])
    parser.add_argument("--port", type=int, default=int(morph.get("http_port", 8765)))
    parser.add_argument("--robot-port", type=int, default=int(morph["udp"]["robot_port"]))
    parser.add_argument("--gcs-port", type=int, default=int(morph["udp"]["gcs_port"]))
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    url = f"http://{args.host}:{args.port}/"
    if http_alive(args.host, args.port):
        print(f"Ground station already running at {url}", flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        return 0
    try:
        hub = Hub(args.host, args.robot_port, args.gcs_port)
    except OSError as exc:
        print(
            f"UDP port {args.gcs_port} on {args.host} is already in use: {exc}",
            file=sys.stderr,
            flush=True,
        )
        return 1
    thread = threading.Thread(target=hub.loop, daemon=True)
    thread.start()
    ThreadingHTTPServer.allow_reuse_address = True
    try:
        server = ThreadingHTTPServer((args.host, args.port), make_handler(hub))
    except OSError as exc:
        hub.close()
        if http_alive(args.host, args.port):
            print(f"Ground station already running at {url}", flush=True)
            if not args.no_browser:
                webbrowser.open(url)
            return 0
        print(
            f"HTTP port {args.port} on {args.host} is already in use: {exc}",
            file=sys.stderr,
            flush=True,
        )
        return 1
    print(f"Ground station {url}", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        hub.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
