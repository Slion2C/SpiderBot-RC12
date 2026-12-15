"""Port-conflict behavior for the local ground station. No Webots."""
import json
import os
import socket
import subprocess
import sys
import time
import unittest
from pathlib import Path
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
from embedded_protocol import (
    FrameDecoder, MSG_MISSION_CTRL, MSG_TELEMETRY_SUMMARY, decode_mission, pack_frame,
)


def free_port(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def free_udp_port():
    return free_port(socket.SOCK_DGRAM)


def port_open(port):
    try:
        with socket.create_connection(("127.0.0.1", port), 0.2):
            return True
    except OSError:
        return False


class GroundStationReuseTests(unittest.TestCase):
    def test_second_http_listener_exits_cleanly(self):
        http = free_port()
        gcs = free_udp_port()
        robot = free_udp_port()
        command = [
            sys.executable, str(ROOT / "tools" / "ground_station.py"),
            "--no-browser", "--host", "127.0.0.1",
            "--port", str(http), "--gcs-port", str(gcs), "--robot-port", str(robot),
        ]
        first = subprocess.Popen(command, cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            deadline = time.time() + 8.0
            while time.time() < deadline and not port_open(http):
                if first.poll() is not None:
                    err = first.stderr.read().decode("utf-8", "replace")
                    self.fail(err)
                time.sleep(0.05)
            self.assertTrue(port_open(http))
            second = subprocess.run(command, cwd=str(ROOT), capture_output=True, text=True, timeout=10)
            self.assertEqual(second.returncode, 0, second.stderr)
            self.assertIn(f"Ground station already running at http://127.0.0.1:{http}/", second.stdout)
        finally:
            if first.poll() is None:
                first.kill()
            first.communicate(timeout=5)

    def test_udp_already_bound_is_a_clear_error(self):
        http = free_port()
        robot = free_udp_port()
        held = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        held.bind(("127.0.0.1", 0))
        gcs = held.getsockname()[1]
        try:
            result = subprocess.run(
                [sys.executable, str(ROOT / "tools" / "ground_station.py"),
                 "--no-browser", "--host", "127.0.0.1",
                 "--port", str(http), "--gcs-port", str(gcs), "--robot-port", str(robot)],
                cwd=str(ROOT), capture_output=True, text=True, timeout=10,
            )
        finally:
            held.close()
        self.assertEqual(result.returncode, 1, result.stdout)
        self.assertIn("already in use", result.stderr)
        self.assertIn(str(gcs), result.stderr)

    def test_telemetry_history_and_hud_endpoints(self):
        http = free_port()
        gcs = free_udp_port()
        robot = free_udp_port()
        command = [
            sys.executable, str(ROOT / "tools" / "ground_station.py"),
            "--no-browser", "--host", "127.0.0.1",
            "--port", str(http), "--gcs-port", str(gcs), "--robot-port", str(robot),
        ]
        proc = subprocess.Popen(command, cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            deadline = time.time() + 8.0
            while time.time() < deadline and not port_open(http):
                time.sleep(0.05)
            self.assertTrue(port_open(http))

            html = urlopen(f"http://127.0.0.1:{http}/", timeout=2).read().decode("utf-8")
            self.assertIn('id="chart"', html)
            self.assertIn('id="ctrl-source"', html)
            self.assertIn('id="foot-grid"', html)

            for seq, t_val, pwr in ((1, 1.0, 9.4), (2, 1.2, 12.8)):
                telem = {
                    "t": t_val,
                    "mode": "WHEEL_ROVER",
                    "cmd_source": "GCS_UDP",
                    "velocity": [0.6, 0.0, 0.0],
                    "contacts": {"FL": False, "FR": False, "ML": False, "MR": False, "RL": False, "RR": False},
                    "sensor_fault": ["FR"],
                    "embedded": {"power_w": pwr, "soc": 0.95, "timing": {"max_ms": 8.2, "jitter_ms": 0.3}},
                }
                tx.sendto(pack_frame(MSG_TELEMETRY_SUMMARY, seq, json.dumps(telem).encode("utf-8")), ("127.0.0.1", gcs))
                time.sleep(0.05)

            state = json.loads(urlopen(f"http://127.0.0.1:{http}/api/state", timeout=2).read().decode("utf-8"))
            self.assertTrue(state["link_online"])
            self.assertEqual(state["cmd_source"], "GCS_UDP")
            self.assertEqual(state["sensor_fault"], ["FR"])
            self.assertEqual(len(state["history"]), 2)
            self.assertAlmostEqual(state["history"][-1][1], 12.8, places=2)

            reset_telem = {"t": 0.1, "mode": "HEXAPOD_WALK", "velocity": [0.0, 0.0, 0.0], "embedded": {"power_w": 2.5, "soc": 1.0, "timing": {}}}
            tx.sendto(pack_frame(MSG_TELEMETRY_SUMMARY, 3, json.dumps(reset_telem).encode("utf-8")), ("127.0.0.1", gcs))
            time.sleep(0.05)
            after_reset = json.loads(urlopen(f"http://127.0.0.1:{http}/api/state", timeout=2).read().decode("utf-8"))
            self.assertEqual(len(after_reset["history"]), 1)

            req = Request(
                f"http://127.0.0.1:{http}/api/command",
                data=b'{"morph":"STEALTH_CRAWL"}',
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            resp = json.loads(urlopen(req, timeout=2).read().decode("utf-8"))
            self.assertTrue(resp["ok"])
        finally:
            tx.close()
            if proc.poll() is None:
                proc.kill()
            proc.communicate(timeout=5)

    def test_hunt_command_sends_mission_frame_to_robot(self):
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.bind(("127.0.0.1", 0))
        robot = rx.getsockname()[1]
        http = free_port()
        gcs = free_udp_port()
        command = [
            sys.executable, str(ROOT / "tools" / "ground_station.py"),
            "--no-browser", "--host", "127.0.0.1",
            "--port", str(http), "--gcs-port", str(gcs), "--robot-port", str(robot),
        ]
        proc = subprocess.Popen(command, cwd=str(ROOT), stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            deadline = time.time() + 8.0
            while time.time() < deadline and not port_open(http):
                if proc.poll() is not None:
                    self.fail(proc.stderr.read().decode("utf-8", "replace"))
                time.sleep(0.05)
            self.assertTrue(port_open(http))

            req = Request(
                f"http://127.0.0.1:{http}/api/command",
                data=b'{"mission": "hunt"}',
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            resp = json.loads(urlopen(req, timeout=2).read().decode("utf-8"))
            self.assertTrue(resp["ok"])

            rx.settimeout(0.2)
            decoder = FrameDecoder()
            actions = []
            deadline = time.time() + 3.0
            while time.time() < deadline and "hunt" not in actions:
                try:
                    datagram, _addr = rx.recvfrom(65535)
                except socket.timeout:
                    continue
                for msg_id, _seq, payload in decoder.feed(datagram):
                    if msg_id == MSG_MISSION_CTRL:
                        actions.append(decode_mission(payload))
            self.assertIn("hunt", actions)
        finally:
            rx.close()
            if proc.poll() is None:
                proc.kill()
            proc.communicate(timeout=5)

    def test_cross_platform_launcher_dry_run(self):
        env = dict(os.environ, WEBOTS_BIN=str(Path(__file__).resolve()))
        result = subprocess.run(
            [sys.executable, str(ROOT / "tools" / "launch_capstone.py"), "--world", "capstone", "--dry-run"],
            cwd=str(ROOT),
            capture_output=True,
            text=True,
            env=env,
            timeout=10,
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        plan = json.loads(result.stdout)
        self.assertTrue(plan["builder"].endswith("build_morph_model.py"))
        self.assertTrue(plan["world"].endswith("capstone_morph_arena.wbt"))
        # The configured port is preferred, but the launcher falls back to the next
        # free port when another service already owns it (this host may have one).
        cfg = json.loads((ROOT / "config_morph.json").read_text(encoding="utf-8"))
        base = int(cfg.get("http_port", 8765))
        self.assertTrue(plan["gcs_url"].startswith("http://127.0.0.1:"), plan["gcs_url"])
        port = int(plan["gcs_url"].rsplit(":", 1)[1].rstrip("/"))
        self.assertIn(port, range(base, base + 50))


