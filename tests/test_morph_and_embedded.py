"""Morph, protocol, vision, and capstone tests. No Webots import."""
import json
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))
sys.path.insert(0, str(ROOT / "tools"))

from body_controller import BodyController
from capstone_mission import CapstoneMission
from embedded_protocol import (
    CODE_TO_MORPH, FrameDecoder, MSG_CAMERA_CHUNK, MSG_COMMAND_VEL, camera_chunks,
    crc16_ccitt, decode_fault, decode_mission, decode_morph, decode_velocity,
    pack_fault, pack_frame, pack_heartbeat, pack_mission, pack_morph, pack_velocity,
)
from embedded_runtime import EmbeddedRuntime
from frames import to_body, to_local
from kinematics import LEGS, body_to_leg, hip, inverse, neutral
from morph_controller import MorphController
from state_estimator import StateEstimator
from vision_beacon import detect_beacon, encode_png
from build_model import leg_model
from build_morph_model import _mast, _wheel, load_configs


def _configs():
    cfg = json.loads((ROOT / "config.json").read_text(encoding="utf-8"))
    morph = json.loads((ROOT / "config_morph.json").read_text(encoding="utf-8"))
    return cfg, morph


def _good(cfg):
    feet = {leg: [neutral(leg, cfg)[0], neutral(leg, cfg)[1], 0.0] for leg in LEGS}
    q = {leg: [0.0, -0.4, 1.2] for leg in LEGS}
    return {
        "tilt": 0.01, "contacts": 6, "swinging": False, "speed": 0.0, "wheel_speed": 0.0,
        "feet": feet, "com": [0.0, 0.0, 0.1], "q": q, "beacon": None,
    }


def _settle(morph, sensors, dt=0.05, limit=8.0):
    steps = int(limit / dt)
    for _ in range(steps):
        morph.update(dt, 0.0, 0.0, sensors)
        if not morph.busy:
            return
    raise AssertionError((morph.mode, morph.phase, morph.trace))


class ProtocolTests(unittest.TestCase):
    def test_crc_known_vector(self):
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

    def test_pack_roundtrip_and_bad_crc(self):
        frame = pack_velocity(7, 0.2, -0.1, 0.5)
        decoder = FrameDecoder()
        found = decoder.feed(frame)
        self.assertEqual(len(found), 1)
        self.assertEqual(found[0][0], MSG_COMMAND_VEL)
        vx, vy, wz = decode_velocity(found[0][2])
        self.assertAlmostEqual(vx, 0.2)
        self.assertAlmostEqual(vy, -0.1)
        self.assertAlmostEqual(wz, 0.5)
        broken = bytearray(frame)
        broken[8] ^= 0x01
        decoder.feed(bytes(broken))
        self.assertGreaterEqual(decoder.crc_failures, 1)
        self.assertEqual(decoder.frames, 1)

    def test_half_then_sticky_and_seq_gap(self):
        first = pack_heartbeat(1, 10)
        second = pack_morph(4, "WHEEL_ROVER")
        blob = first + second
        decoder = FrameDecoder()
        self.assertEqual(decoder.feed(blob[:5]), [])
        found = decoder.feed(blob[5:])
        self.assertEqual(len(found), 2)
        self.assertEqual(decode_morph(found[1][2]), "WHEEL_ROVER")
        decoder.feed(pack_fault(1, "low_battery", True))
        decoder.feed(pack_fault(4, "clear"))
        self.assertEqual(decoder.dropped, 2)
        self.assertEqual(decode_fault(pack_fault(1, "depth_blackout")[7:9]), ("depth_blackout", True))
        self.assertEqual(decode_mission(pack_mission(1, "estop")[7:8]), "estop")
        self.assertEqual(CODE_TO_MORPH[2], "WHEEL_ROVER")

    def test_camera_chunks_reassemble(self):
        blob = b"xyz" * 400
        payloads = camera_chunks(9, blob, mtu=900)
        decoder = FrameDecoder()
        raw = b"".join(pack_frame(MSG_CAMERA_CHUNK, i + 1, piece) for i, piece in enumerate(payloads))
        found = decoder.feed(raw)
        self.assertEqual(len(found), len(payloads))
        from embedded_protocol import parse_camera_chunk
        parts = {}
        total = 0
        for _msg, _seq, payload in found:
            frame_id, index, _count, total, piece = parse_camera_chunk(payload)
            parts[index] = piece
            self.assertEqual(frame_id, 9)
        self.assertEqual(b"".join(parts[i] for i in range(len(parts))), blob)
        self.assertEqual(total, len(blob))


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        _cfg, self.morph = _configs()
        self.runtime = EmbeddedRuntime(self.morph)

    def test_soc_thermal_watchdog_and_faults(self):
        power = self.runtime.update_power(10.0, [(1.0, 2.0)])
        self.assertAlmostEqual(power, 2.5 + abs(1.0 * 2.0) / 0.72, places=6)
        self.assertAlmostEqual(self.runtime.soc, 1.0 - power * 10.0 / 89100.0, places=6)
        self.runtime.update_thermal(1.0, {"knee": 2.0})
        self.assertAlmostEqual(self.runtime.temps["knee"], 25.0 + 1.4, places=6)
        self.runtime.update_thermal(1.0, {"knee": 0.0})
        self.assertLess(self.runtime.temps["knee"], 26.4)
        self.runtime.feed(0.0)
        self.assertFalse(self.runtime.watchdog_expired(0.4))
        self.assertTrue(self.runtime.watchdog_expired(0.6))
        self.runtime.inject("foot_sensor_dropout", True)
        self.assertTrue(self.runtime.active("foot_sensor_dropout"))
        self.runtime.inject("clear")
        self.assertFalse(self.runtime.active())
        self.runtime.inject("low_battery", True)
        self.runtime.update_power(0.01, [])
        self.assertLessEqual(self.runtime.soc, 0.05)
        self.assertEqual(self.runtime.speed_scale, 0.25)
        self.runtime.inject("clear")
        self.runtime.update_power(0.01, [])
        self.assertGreater(self.runtime.soc, 0.9)
        self.assertEqual(self.runtime.speed_scale, 1.0)


class MorphTests(unittest.TestCase):
    def setUp(self):
        self.cfg, morph = _configs()
        self.morph_cfg = morph
        self.good = _good(self.cfg)
        self.morph = MorphController(self.cfg, morph)

    def test_differential_and_ramp(self):
        left, right = self.morph.differential(0.2, 0.0)
        self.assertAlmostEqual(left, 10.0)
        self.assertAlmostEqual(right, 10.0)
        left, right = self.morph.differential(0.0, 1.0)
        self.assertAlmostEqual(left, -2.5)
        self.assertAlmostEqual(right, 2.5)
        self.assertTrue(self.morph.request("WHEEL_ROVER", self.good))
        _settle(self.morph, self.good)
        self.assertEqual(self.morph.mode, "WHEEL_ROVER")
        self.assertEqual(self.morph.phase, "IDLE")
        self.morph.update(0.1, 0.2, 0.0, self.good)
        step = self.morph_cfg["wheel_accel"] * 0.1
        self.assertAlmostEqual(self.morph.wheel_omega["FL"], step)
        self.assertAlmostEqual(self.morph.wheel_omega["FR"], step)
        self.assertLess(self.morph.wheel_omega["FL"], 10.0)

    def test_wheel_accel_override(self):
        self.assertTrue(self.morph.request("WHEEL_ROVER", self.good))
        _settle(self.morph, self.good)
        self.morph.update(0.1, 1.4, 0.0, self.good)
        base = self.morph.wheel_omega["FL"]
        self.assertAlmostEqual(base, self.morph_cfg["wheel_accel"] * 0.1)
        self.morph.wheel_accel_override = 90.0
        self.morph.update(0.1, 1.4, 0.0, self.good)
        self.assertAlmostEqual(self.morph.wheel_omega["FL"], base + 9.0)
        self.morph.wheel_accel_override = None
        self.morph.update(0.1, 1.4, 0.0, self.good)
        self.assertAlmostEqual(self.morph.wheel_omega["FL"], base + 9.0 + self.morph_cfg["wheel_accel"] * 0.1)

    def test_foot_toe_and_look(self):
        morph = self.morph_cfg
        self.assertIn("foot", morph)
        self.assertIn("look", morph)
        leg_cfg = dict(self.cfg)
        leg_cfg.update(morph.get("gait_overrides") or {})
        leg_cfg["foot"] = morph["foot"]
        leg_cfg["look"] = morph["look"]
        proto = leg_model("FL", leg_cfg)
        self.assertIn('name "FL_toe"', proto)
        self.assertIn('name "FL_toe_sensor"', proto)
        self.assertIn("minStop -0.55 maxStop 0.2 springConstant 0.15 dampingConstant 0.003", proto)
        self.assertNotIn('RotationalMotor { name "FL_toe', proto)
        self.assertIn('contactMaterial "foot"', proto)
        self.assertIn('name "FL_toe"', proto)
        self.assertNotIn('name "FL_toe"', leg_model("FL", self.cfg))
        toe_mass = morph["foot"]["toe"]["mass"]
        self.assertIn(f"mass %<= fields.massScale.value * {self.cfg['foot_mass'] - 0.002 - toe_mass:.3f} >%", proto)
        self.assertEqual(proto.count('contactMaterial "foot"'), 2)

    def test_paths_and_gates(self):
        self.assertTrue(self.morph.request("WHEEL_ROVER", self.good))
        _settle(self.morph, self.good)
        blocked = dict(self.good, wheel_speed=1.0)
        self.assertFalse(self.morph.request("HEXAPOD_WALK", blocked))
        self.assertEqual(self.morph.reject_reason, "wheel_speed")
        coasting = dict(self.good, speed=0.2)
        self.assertFalse(self.morph.request("HEXAPOD_WALK", coasting))
        self.assertEqual(self.morph.reject_reason, "speed")
        self.assertTrue(self.morph.request("HEXAPOD_WALK", self.good))
        _settle(self.morph, self.good)
        self.assertEqual(self.morph.mode, "HEXAPOD_WALK")
        self.assertIn("HEXAPOD_WALK", self.morph.trace)
        for mode in ("STEALTH_CRAWL", "HEXAPOD_WALK", "SENTRY_GIMBAL", "HEXAPOD_WALK"):
            self.assertTrue(self.morph.request(mode, self.good), self.morph.reject_reason)
            _settle(self.morph, self.good)
            self.assertEqual(self.morph.mode, mode)
        fresh = MorphController(self.cfg, self.morph_cfg)
        for sensors, reason in (
            (dict(self.good, tilt=1.0), "tilt"),
            (dict(self.good, contacts=2), "contacts"),
            (dict(self.good, swinging=True), "swinging"),
            (dict(self.good, speed=1.0), "speed"),
        ):
            self.assertFalse(fresh.request("WHEEL_ROVER", sensors))
            self.assertEqual(fresh.reject_reason, reason)
        for leg, angles in self.morph.fold_targets.items():
            for angle, (low, high) in zip(angles, self.cfg["joint_limits_deg"]):
                self.assertGreaterEqual(angle, math.radians(low) - 1e-6)
                self.assertLessEqual(angle, math.radians(high) + 1e-6)
        for angles in self.morph.unfold_targets.values():
            for angle, (low, high) in zip(angles, self.cfg["joint_limits_deg"]):
                self.assertGreaterEqual(angle, math.radians(low) - 1e-6)
                self.assertLessEqual(angle, math.radians(high) + 1e-6)

    def test_wheel_to_crawl_and_wave(self):
        self.assertTrue(self.morph.request("WHEEL_ROVER", self.good))
        _settle(self.morph, self.good)
        self.assertTrue(self.morph.request("STEALTH_CRAWL", self.good))
        _settle(self.morph, self.good)
        self.assertEqual(self.morph.mode, "STEALTH_CRAWL")
        self.assertIn("HEXAPOD_WALK", self.morph.trace)
        self.assertTrue(self.morph.request("HEXAPOD_WALK", self.good))
        _settle(self.morph, self.good)
        idle = self.morph.sentry_rpy(0.0, None)
        locked = self.morph.sentry_rpy(0.0, {"detected": True, "cx_norm": 1.0, "cy_norm": 0.0})
        self.assertLess(locked[2], idle[2])
        self.assertTrue(self.morph.request("WAVE_GREET", self.good))
        _settle(self.morph, self.good)
        self.assertEqual(self.morph.mode, "HEXAPOD_WALK")
        self.assertIn("WAVE_GREET", self.morph.trace)
        bad = dict(self.good, feet={leg: [0.0, 0.0, 0.0] for leg in LEGS})
        self.assertFalse(self.morph.request("WAVE_GREET", bad))
        self.assertEqual(self.morph.reject_reason, "support_margin")

    def test_sentry_closed_loop_manual_and_step_clamp(self):
        self.assertTrue(self.morph.request("SENTRY_GIMBAL", self.good))
        _settle(self.morph, self.good)
        for _ in range(15):
            self.morph.update(0.05, 0.0, 0.0, self.good)
        self.assertEqual(self.morph.sentry_state, "SCANNING")
        beacon_right_low = dict(self.good, beacon={"detected": True, "cx_norm": 0.45, "cy_norm": 0.30})
        for _ in range(25):
            self.morph.update(0.05, 0.0, 0.0, beacon_right_low)
        self.assertEqual(self.morph.sentry_state, "LOCKED")
        self.assertLess(self.morph.rpy_offset[2], -0.05)
        self.assertGreater(self.morph.rpy_offset[1], 0.05)
        self.assertAlmostEqual(self.morph.rpy_offset[0], 0.0, places=2)
        # Manual remote gimbal steering overrides and holds aim; reset returns to lock/scan.
        for _ in range(20):
            self.morph.update(0.05, 0.12, 0.45, beacon_right_low, vy=0.06)
        self.assertEqual(self.morph.sentry_state, "MANUAL")
        self.assertLess(self.morph.rpy_offset[1], 0.0)
        self.assertGreater(self.morph.rpy_offset[2], 0.0)
        self.morph.reset_sentry_aim()
        self.morph.update(0.05, 0.0, 0.0, self.good)
        self.assertEqual(self.morph.sentry_state, "SCANNING")
        # Workspace clamping prevents ValueError when feet straddle uneven terrain steps.
        body = BodyController(self.cfg)
        body.position = [3.85, 0.0, 0.145]
        stepped_feet = {
            leg: [3.85 + neutral(leg, self.cfg)[0] + 0.045, neutral(leg, self.cfg)[1],
                  0.050 if leg[0] == "F" else 0.025]
            for leg in LEGS
        }
        body.rpy_offset = (0.28, 0.35, 0.40)
        q_clamped, ankles_clamped = body.solve(stepped_feet, {}, {leg: 0.0 for leg in LEGS})
        self.assertEqual(set(q_clamped.keys()), set(LEGS))
        self.assertEqual(set(ankles_clamped.keys()), set(LEGS))

    def test_body_offset_and_wheel_odometry(self):
        body = BodyController(self.cfg)
        feet = {leg: [neutral(leg, self.cfg)[0], neutral(leg, self.cfg)[1], 0.0] for leg in LEGS}
        suspension = {leg: 0.0 for leg in LEGS}
        base, _ankles = body.solve(feet, {}, suspension)
        body.xy_offset = (0.02, -0.01)
        shifted, _ankles = body.solve(feet, {}, suspension)
        self.assertNotEqual(base["FL"], shifted["FL"])
        body.xy_offset = (0.0, 0.0)
        again, _ankles = body.solve(feet, {}, suspension)
        self.assertEqual(base["FL"], again["FL"])
        estimator = StateEstimator(self.cfg, known_flat=True)
        estimator.apply_wheel_odometry(1.0, 0.5, [0.0, 0.0, 0.0], 0.2, 0.056)
        self.assertAlmostEqual(estimator.position[0], 0.1)
        self.assertAlmostEqual(estimator.position[2], 0.056)
        estimator.apply_wheel_odometry(1.5, 0.5, [0.0, 0.0, math.pi / 2], 0.2, 0.056)
        self.assertAlmostEqual(estimator.position[1], 0.1, places=6)
        estimator.position = [0.2, -0.1, 0.117]
        q = {leg: inverse(body_to_leg(neutral(leg, self.cfg), leg, self.cfg), self.cfg) for leg in LEGS}
        zeros = {leg: 0.0 for leg in LEGS}
        estimator.reanchor_from_feet([0.0, 0.0, 0.3], q, zeros, zeros, zeros)
        self.assertEqual(len(estimator.anchors), 6)
        self.assertAlmostEqual(estimator.position[0], 0.2)
        self.assertAlmostEqual(estimator.position[1], -0.1)

    def test_jack_stance_feet_clear_the_hip(self):
        body = BodyController(self.cfg)
        coxa = self.cfg["lengths"][0]
        suspension = {leg: 0.0 for leg in LEGS}
        for z, rpy in ((0.056, [0.0, 0.0, 0.2]), (0.083, [0.05, -0.08, 0.2]), (0.117, [0.0, 0.0, -0.4])):
            body.position = [0.35, 0.0, z]
            body.rpy = rpy[:]
            feet = self.morph.jack_stance_feet(body.position, body.rpy)
            for leg in LEGS:
                self.assertEqual(feet[leg][2], 0.0)
                local = body_to_leg(to_body(feet[leg], body.position, body.rpy), leg, self.cfg)
                self.assertGreater(math.hypot(local[0], local[1]), coxa + 0.05)
            body.solve(feet, {}, suspension)
        hx, hy = hip("FL", self.cfg)
        planted = to_local([hx, hy, -body.position[2]], body.position, body.rpy)
        slipped = dict(feet)
        slipped["FL"] = [planted[0], planted[1], 0.0]
        with self.assertRaises(ValueError):
            body.solve(slipped, {}, suspension)

    def test_gait_overrides_and_crawl_gait(self):
        self.assertEqual(self.morph_cfg["crawl_gait"], "tripod")
        self.assertEqual(self.morph_cfg["crawl_speed_cap"], 0.15)
        self.assertEqual(self.morph_cfg["wheel_cruise"], 0.75)
        self.assertEqual(self.morph_cfg["wheel_max_speed"], 80.0)
        self.assertEqual(self.morph_cfg["foot"]["toe"]["mass"], 0.002)
        self.assertEqual(self.morph_cfg["hunt"]["capture_range_m"], 1.25)
        self.assertEqual(self.morph_cfg["transition"]["lowering_s"], 0.45)
        overrides = self.morph_cfg["gait_overrides"]
        self.assertEqual(overrides["cruise_speed"], 0.18)
        self.assertEqual(overrides["max_velocity"], 14.0)
        self.assertEqual(overrides["motor_pid"], [32.0, 0.0, 0.15])
        self.assertEqual(self.morph_cfg["walk_motor"]["acceleration"], 165)
        self.assertEqual(self.morph_cfg["walk_motor"]["pid"], [56.0, 0.0, 0.18])
        self.assertEqual(overrides["gait_periods"]["tripod"], 0.52)
        self.assertEqual(overrides["flat_settling_seconds"], 0.042)
        self.assertTrue(self.morph.request("STEALTH_CRAWL", self.good))
        seen = set()
        for _ in range(200):
            self.morph.update(0.05, 0.0, 0.0, self.good)
            if self.morph.gait_edge:
                seen.add(self.morph.gait_edge)
            if self.morph.mode == "STEALTH_CRAWL" and not self.morph.busy:
                break
        self.assertIn("tripod", seen)
        self.assertNotIn("wave", seen)
        leg_cfg = dict(self.cfg)
        leg_cfg.update(overrides)
        proto = leg_model("FL", leg_cfg)
        self.assertIn("maxVelocity 14.0", proto)
        self.assertIn("controlPID 32 0 0.15", proto)
        self.assertIn("acceleration 90", proto)
        self.assertIn("maxVelocity 5.5", _mast(self.cfg, self.morph_cfg))


class VisionAndMissionTests(unittest.TestCase):
    def test_beacon_and_png(self):
        width, height = 40, 30
        gray = bytearray([30, 30, 30, 255]) * (width * height)
        self.assertFalse(detect_beacon(bytes(gray), width, height)["detected"])
        frame = bytearray(gray)
        for y in range(8, 20):
            for x in range(12, 28):
                i = (y * width + x) * 4
                frame[i:i + 4] = bytes((0, 0, 240, 255))
        found = detect_beacon(bytes(frame), width, height)
        self.assertTrue(found["detected"])
        self.assertEqual(found["color"], "red")
        self.assertGreater(found["confidence"], 0.2)
        png = encode_png(bytes(frame), width, height)
        self.assertTrue(png.startswith(b"\x89PNG\r\n\x1a\n"))

    def test_capstone_marches_and_aborts(self):
        mission = CapstoneMission()
        mission.start()
        mode = "HEXAPOD_WALK"
        busy = False
        x = 0.0
        phases = []
        for _ in range(2000):
            detected = mission.phase == "S4_SENTRY_SEARCH" and mode == "SENTRY_GIMBAL"
            out = mission.update(0.1, x, mode, busy, detected)
            phases.append(out["phase"])
            if out["phase"] == "S1_WHEEL_SPRINT" and out["vx"]:
                self.assertAlmostEqual(out["vx"], 0.75)
            if out["phase"] == "S2_TUNNEL_PASS" and out["vx"]:
                self.assertAlmostEqual(out["vx"], 0.14)
            if out["phase"] == "S3_TERRAIN_CLIMB":
                self.assertEqual(out.get("terrain_gait"), "wave")
                if out["vx"]:
                    self.assertAlmostEqual(out["vx"], 0.088)
            if out["done"]:
                break
            wanted = out["morph"]
            if wanted == "WAVE_GREET":
                mode, busy = "WAVE_GREET", False
            elif wanted:
                mode, busy = wanted, False
            elif mode == "WAVE_GREET":
                mode, busy = "HEXAPOD_WALK", False
            else:
                x += out["vx"] * 0.1
                busy = False
        self.assertIn("S1_WHEEL_SPRINT", phases)
        self.assertIn("S2_TUNNEL_PASS", phases)
        self.assertIn("S3_TERRAIN_CLIMB", phases)
        self.assertIn("S4_SENTRY_SEARCH", phases)
        self.assertIn("S5_WAVE_COMPLETE", phases)
        self.assertTrue(mission.phase == "DONE" or phases[-1] == "DONE")
        other = CapstoneMission()
        other.start()
        other.abort()
        stopped = other.update(0.1, 0.0, "HEXAPOD_WALK", False)
        self.assertEqual(other.phase, "ABORTED")
        self.assertFalse(stopped["active"])
        self.assertEqual(stopped["vx"], 0.0)

    def test_model_names(self):
        cfg, morph = load_configs()
        wheel_fl = _wheel("FL", morph["wheel_axis"][0], morph)
        self.assertIn("wheel_FL", wheel_fl)
        self.assertEqual(wheel_fl.count("Pose { rotation 1 0 0 1.57079632679"), 2)
        self.assertIn("mast_pitch", _mast(cfg, morph))
        self.assertIn("maxVelocity 5.5", _mast(cfg, morph))
        self.assertIn('contactMaterial "wheel"', _wheel("FR", morph["wheel_axis"][1], morph))


if __name__ == "__main__":
    unittest.main()

