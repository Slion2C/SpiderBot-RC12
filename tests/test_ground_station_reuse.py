"""Port-conflict behavior for the local ground station. No Webots."""
import socket
import subprocess
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def free_port():
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()
    return port


def port_open(port):
    try:
        with socket.create_connection(("127.0.0.1", port), 0.2):
            return True
    except OSError:
        return False


class GroundStationReuseTests(unittest.TestCase):
    def test_second_http_listener_exits_cleanly(self):
        http = free_port()
        gcs = free_port()
        robot = free_port()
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
        gcs = free_port()
        robot = free_port()
        held = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        held.bind(("127.0.0.1", gcs))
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
