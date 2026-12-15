"""Compile the C99 firmware reference and check it against embedded_protocol.py."""
import json
import os
import shutil
import struct
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

from body_controller import BodyController
from embedded_protocol import (
    MSG_COMMAND_VEL, MSG_FAULT_INJECT, MSG_HEARTBEAT, MSG_MISSION_CTRL, MSG_MORPH_REQ,
    FrameDecoder, decode_fault, decode_mission, decode_morph, decode_velocity,
    pack_fault, pack_frame, pack_heartbeat, pack_mission, pack_morph, pack_velocity,
)
from frames import foot_body
from kinematics import LEGS, neutral
from morph_controller import MorphController


def find_gcc():
    found = shutil.which("gcc")
    if found:
        return found
    homes = [os.environ.get("WEBOTS_HOME", ""), r"D:\Webots"]
    for home in homes:
        if not home:
            continue
        candidate = Path(home) / "msys64" / "mingw64" / "bin" / "gcc.exe"
        if candidate.is_file():
            return str(candidate)
    return None


def sample_frames():
    """Same order as firmware/test_c_interop.c build_samples()."""
    return [
        pack_velocity(7, 0.2, -0.1, 0.5),
        pack_morph(4, "WHEEL_ROVER"),
        pack_fault(1, "low_battery", True),
        pack_fault(4, "clear"),
        pack_mission(1, "estop"),
        pack_heartbeat(1, 10),
        pack_morph(2, "HEXAPOD_WALK"),
        pack_morph(3, "STEALTH_CRAWL"),
        pack_morph(5, "SENTRY_GIMBAL"),
        pack_morph(6, "WAVE_GREET"),
        pack_mission(8, "start"),
        pack_mission(9, "stop"),
        pack_fault(10, "depth_blackout", False),
        pack_fault(11, "foot_sensor_dropout", True),
        pack_velocity(12, 0.0, 0.0, 0.0),
        pack_mission(13, "hunt"),
    ]


def decode_fields(msg_id, payload):
    if msg_id == MSG_COMMAND_VEL:
        return ("vel", decode_velocity(payload))
    if msg_id == MSG_MORPH_REQ:
        return ("morph", decode_morph(payload))
    if msg_id == MSG_FAULT_INJECT:
        return ("fault", decode_fault(payload))
    if msg_id == MSG_MISSION_CTRL:
        return ("mission", decode_mission(payload))
    if msg_id == MSG_HEARTBEAT:
        return ("heartbeat", struct.unpack("<I", payload[:4])[0])
    return ("raw", payload)


def chunk_blob(chunks):
    out = struct.pack("<I", len(chunks))
    for chunk in chunks:
        out += struct.pack("<I", len(chunk)) + chunk
    return out


def parse_c_decode(text):
    frames = []
    stats = None
    pending = None
    for line in text.splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "CHUNK":
            if pending not in (None, 0):
                raise AssertionError(("chunk count mismatch", pending))
            pending = int(parts[2])
            continue
        if parts[0] == "STATS":
            if pending not in (None, 0):
                raise AssertionError(("chunk count mismatch", pending))
            pending = 0
            stats = tuple(int(part) for part in parts[1:])
            continue
        msg = int(parts[0], 16)
        seq = int(parts[1])
        payload = b"" if parts[2] == "-" else bytes.fromhex(parts[2])
        frames.append((msg, seq, payload))
        if pending is not None:
            pending -= 1
    if pending not in (None, 0):
        raise AssertionError(("chunk count mismatch", pending, frames))
    return frames, stats


class CFirmwareInteropTests(unittest.TestCase):
    exe = None
    gcc = None

    @classmethod
    def setUpClass(cls):
        gcc = find_gcc()
        if not gcc:
            raise unittest.SkipTest("gcc not found")
        cls.gcc = gcc
        build = ROOT / "firmware" / "build"
        build.mkdir(exist_ok=True)
        cls.exe = build / "test_c_interop.exe"
        env = os.environ.copy()
        gcc_bin = Path(gcc).resolve().parent
        path_prefix = [str(gcc_bin)]
        if (gcc_bin / "cpp").is_dir():
            path_prefix.insert(0, str(gcc_bin / "cpp"))
        env["PATH"] = os.pathsep.join(path_prefix) + os.pathsep + env.get("PATH", "")
        cls.env = env
        sources = [
            ROOT / "firmware" / "spider_protocol.c",
            ROOT / "firmware" / "spider_watchdog.c",
            ROOT / "firmware" / "spider_kinematics.c",
            ROOT / "firmware" / "test_c_interop.c",
        ]
        compile_exe = subprocess.run(
            [gcc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", *[str(path) for path in sources], "-o", str(cls.exe), "-lm"],
            cwd=str(ROOT),
            capture_output=True,
            text=True,
            env=env,
        )
        if compile_exe.returncode != 0:
            raise AssertionError(compile_exe.stderr or compile_exe.stdout)
        template = subprocess.run(
            [gcc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-c",
             str(ROOT / "firmware" / "freertos_tasks_template.c"),
             "-o", str(build / "freertos_tasks_template.o")],
            cwd=str(ROOT / "firmware"),
            capture_output=True,
            text=True,
            env=env,
        )
        if template.returncode != 0:
            raise AssertionError(template.stderr or template.stdout)

    def run_c(self, args, stdin=None):
        return subprocess.run(
            [str(self.exe), *args],
            input=stdin,
            capture_output=True,
            env=self.env,
            check=False,
        )

    def test_self_test_passes(self):
        result = self.run_c(["--self-test"])
        self.assertEqual(result.returncode, 0, result.stderr.decode("utf-8", "replace"))
        self.assertIn(b"SELF-TEST PASS", result.stdout)

    def test_emit_samples_match_python_and_decode(self):
        expected = b"".join(sample_frames())
        emitted = self.run_c(["--emit-samples"])
        self.assertEqual(emitted.returncode, 0, emitted.stderr.decode("utf-8", "replace"))
        self.assertEqual(emitted.stdout, expected)
        python_decoder = FrameDecoder()
        python_frames = python_decoder.feed(expected)
        decoded = self.run_c(["--decode-stdin"], stdin=chunk_blob([expected]))
        self.assertEqual(decoded.returncode, 0, decoded.stderr.decode("utf-8", "replace"))
        c_frames, stats = parse_c_decode(decoded.stdout.decode("ascii"))
        self.assertEqual([(msg, seq, payload) for msg, seq, payload in c_frames],
                         [(msg, seq, payload) for msg, seq, payload in python_frames])
        self.assertEqual(stats, (python_decoder.crc_failures, python_decoder.frames, python_decoder.dropped))
        self.assertEqual([decode_fields(msg, payload) for msg, _seq, payload in c_frames],
                         [decode_fields(msg, payload) for msg, _seq, payload in python_frames])
        self.assertEqual(c_frames[0][2], expected[7:19])

    def test_python_noise_stream_matches_c_decoder(self):
        frames = sample_frames()
        blob = b"".join(frames)
        bad = bytearray(pack_velocity(3, 1.0, 0.0, 0.0))
        bad[8] ^= 0x5A
        half = pack_heartbeat(9, 42)
        opaque = pack_frame(0x02, 6, b"\x01\x02\x03\x04")
        oversized = b"\xAA\x55\x10\x01\x00\x01\x20\x00\x00"
        chunks = [
            b"\x00\xAA\x00" + blob[:5],
            blob[5:40],
            blob[40:] + bytes(bad) + half[:1],
            half[1:] + opaque + oversized + b"\xFF\xAA",
        ]
        python_decoder = FrameDecoder()
        python_frames = []
        for chunk in chunks:
            python_frames.extend(python_decoder.feed(chunk))
        decoded = self.run_c(["--decode-stdin"], stdin=chunk_blob(chunks))
        self.assertEqual(decoded.returncode, 0, decoded.stderr.decode("utf-8", "replace"))
        c_frames, stats = parse_c_decode(decoded.stdout.decode("ascii"))
        self.assertEqual(c_frames, python_frames)
        self.assertEqual(stats, (python_decoder.crc_failures, python_decoder.frames, python_decoder.dropped))
        self.assertGreaterEqual(python_decoder.crc_failures, 1)
        self.assertGreaterEqual(python_decoder.frames, 15)
        heartbeat = [payload for msg, _seq, payload in c_frames if msg == MSG_HEARTBEAT]
        self.assertEqual(struct.unpack("<I", heartbeat[-1][:4])[0], 42)

    def test_kinematics_matches_python_solver(self):
        cfg = json.loads((ROOT / "config.json").read_text(encoding="utf-8"))
        morph_cfg = json.loads((ROOT / "config_morph.json").read_text(encoding="utf-8"))
        dumped = self.run_c(["--kinematics-dump"])
        self.assertEqual(dumped.returncode, 0, dumped.stderr.decode("utf-8", "replace"))
        neutrals = {}
        poses = {}
        folds = {}
        wheels = {}
        for line in dumped.stdout.decode("ascii").splitlines():
            parts = line.split()
            if not parts:
                continue
            tag = parts[0]
            idx = int(parts[1])
            vals = [float(x) for x in parts[2:]]
            if tag == "NEUTRAL":
                neutrals[idx] = vals
            elif tag == "POSE":
                poses[idx] = vals
            elif tag == "FOLD":
                folds[idx] = vals
            elif tag == "WHEEL":
                wheels[idx] = vals

        feet = {}
        normals = {}
        susp_list = [-0.002, 0.001, -0.003, 0.0, -0.0015, 0.0005]
        susp = {}
        for idx, leg in enumerate(LEGS):
            py_nb = neutral(leg, cfg)
            for c_val, py_val in zip(neutrals[idx], py_nb):
                self.assertAlmostEqual(c_val, py_val, places=5)
            feet[leg] = [
                py_nb[0] + 0.005 * (idx - 2),
                py_nb[1] - 0.003 * (idx - 3),
                0.004 * ((idx % 3) - 1),
            ]
            normals[leg] = [0.05, -0.04, 0.9979479]
            susp[leg] = susp_list[idx]

        bc = BodyController(cfg)
        bc.position = [0.014, -0.009, 0.112]
        bc.rpy = [0.07, -0.08, 0.13]
        py_q, py_ankles = bc.solve(feet, normals, susp)
        for idx, leg in enumerate(LEGS):
            c_q0, c_q1, c_q2, c_qa, c_sx, c_sy, c_sz = poses[idx]
            for c_val, py_val in zip((c_q0, c_q1, c_q2), py_q[leg]):
                self.assertAlmostEqual(c_val, py_val, places=5)
            self.assertAlmostEqual(c_qa, py_ankles[leg], places=5)
            py_sole = foot_body(leg, py_q[leg], py_ankles[leg], 0.03, susp[leg], cfg, True)
            for c_val, py_val in zip((c_sx, c_sy, c_sz), py_sole):
                self.assertAlmostEqual(c_val, py_val, places=5)

        mc = MorphController(cfg, morph_cfg)
        py_fold = mc.fold_joint_targets()
        for idx, leg in enumerate(LEGS):
            for c_val, py_val in zip(folds[idx], py_fold[leg]):
                self.assertAlmostEqual(c_val, py_val, places=5)

        for idx, (vx, wz) in enumerate(((0.75, 0.0), (0.35, 1.4), (-1.20, -2.0))):
            py_wl, py_wr = mc.differential(vx, wz)
            self.assertAlmostEqual(wheels[idx][0], py_wl, places=4)
            self.assertAlmostEqual(wheels[idx][1], py_wr, places=4)

