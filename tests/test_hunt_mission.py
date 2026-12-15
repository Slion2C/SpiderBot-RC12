"""Hunt mission state-machine tests. No Webots import."""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "lib"))

from capstone_mission import CapstoneMission
from hunt_mission import HuntMission


def _beacon(cx=0.0, cy=0.0, area=0.02):
    return {"detected": True, "cx_norm": cx, "cy_norm": cy, "area_ratio": area}


class HuntMissionTest(unittest.TestCase):
    def tick(self, mission, mode="WHEEL_ROVER", busy=False, detected=False,
             beacon=None, range_m=None, dt=0.05):
        out = mission.update(dt, 0.0, mode, busy, detected, beacon, range_m)
        self.assertEqual(set(out), {
            "active", "phase", "vx", "wz", "morph", "terrain", "done", "sprint", "range",
        })
        self.assertFalse(out["terrain"])
        self.assertEqual(out["phase"], mission.phase)
        self.assertEqual(out["active"], mission.active)
        self.assertEqual(out["done"], mission.phase == "DONE")
        self.assertEqual(out["sprint"], mission.phase in ("CHASE", "CAPTURE"))
        self.assertEqual(out["range"], mission.range_m)
        return out

    def enter_chase(self, mission, cx=0.0, range_m=0.9, area=0.02):
        """One ready SCAN tick plus one detection tick; leaves the mission in CHASE."""
        self.tick(mission)
        out = self.tick(mission, beacon=_beacon(cx=cx, area=area), range_m=range_m)
        self.assertEqual(out["phase"], "CHASE")
        return out

    def to_capture(self, mission, cx=0.0, cy=0.0, range_m=0.9, area=0.02):
        """Drive SCAN -> CHASE -> CAPTURE with a centered, close beacon."""
        beacon = _beacon(cx=cx, cy=cy, area=area)
        self.tick(mission)
        out = self.tick(mission, beacon=beacon, range_m=range_m)
        self.assertEqual(out["phase"], "CHASE")
        for _ in range(3):
            out = self.tick(mission, beacon=beacon, range_m=range_m)
            self.assertEqual(out["phase"], "CHASE")
        out = self.tick(mission, beacon=beacon, range_m=range_m)
        self.assertEqual(out["phase"], "CAPTURE")
        self.assertTrue(mission.captured)
        self.assertTrue(mission.locked)
        self.assertIsNone(out["morph"])
        return out

    def test_scan_turns_on_legs(self):
        mission = HuntMission()
        self.assertEqual(mission.kind, "hunt")
        self.assertEqual(mission.phase, "IDLE")
        self.assertFalse(mission.active)
        self.assertFalse(mission.started)
        idle = self.tick(mission, mode="HEXAPOD_WALK")
        self.assertEqual(idle["phase"], "IDLE")
        self.assertEqual(idle["vx"], 0.0)
        self.assertEqual(idle["wz"], 0.0)
        self.assertIsNone(idle["morph"])
        self.assertFalse(idle["active"])
        self.assertFalse(idle["sprint"])

        mission.start()
        self.assertEqual(mission.phase, "SCAN")
        self.assertTrue(mission.active)
        self.assertTrue(mission.started)
        ready = self.tick(mission, mode="HEXAPOD_WALK")
        self.assertEqual(ready["phase"], "SCAN")
        self.assertTrue(ready["active"])
        self.assertFalse(ready["sprint"])
        self.assertEqual(ready["morph"], "HEXAPOD_WALK")
        self.assertEqual(ready["vx"], 0.0)
        self.assertAlmostEqual(ready["wz"], 1.3, places=6)

        for mode, busy in (("WHEEL_ROVER", False), ("HEXAPOD_WALK", True)):
            out = self.tick(mission, mode=mode, busy=busy)
            self.assertEqual(out["phase"], "SCAN")
            self.assertEqual(out["vx"], 0.0)
            self.assertEqual(out["wz"], 0.0)
            self.assertEqual(out["morph"], "HEXAPOD_WALK")

    def test_detection_enters_chase_and_steers(self):
        mission = HuntMission()
        mission.start()
        self.tick(mission)
        out = self.tick(mission, beacon=_beacon(), range_m=1.4)
        self.assertEqual(out["phase"], "CHASE")
        self.assertEqual(mission.phase, "CHASE")
        self.assertEqual(out["vx"], 0.0)
        self.assertEqual(out["wz"], 0.0)
        self.assertEqual(out["morph"], "WHEEL_ROVER")
        self.assertTrue(out["sprint"])
        self.assertFalse(mission.captured)

        out = self.tick(mission, beacon=_beacon(cx=0.0), range_m=1.4)
        self.assertEqual(out["phase"], "CHASE")
        self.assertIsNone(out["morph"])
        self.assertAlmostEqual(out["vx"], 1.4, places=6)
        self.assertAlmostEqual(out["wz"], 0.0, places=6)
        self.assertTrue(out["sprint"])

        out = self.tick(mission, beacon=_beacon(cx=0.3), range_m=1.4)
        self.assertLess(out["wz"], 0.0)
        self.assertAlmostEqual(out["wz"], -2.2 * 0.3, places=6)
        self.assertAlmostEqual(out["vx"], 1.4 * (1.0 - 0.6 * 0.3), places=6)
        self.assertAlmostEqual(mission.last_wz, -2.2 * 0.3, places=6)

        # Steering is clamped to +/-turn_limit.
        sharp = HuntMission({"turn_gain": 5.0, "turn_limit": 3.0})
        sharp.start()
        self.enter_chase(sharp, cx=1.0, range_m=1.4)
        out = self.tick(sharp, beacon=_beacon(cx=1.0), range_m=1.4)
        self.assertAlmostEqual(out["wz"], -3.0, places=6)

    def test_speed_budget(self):
        mission = HuntMission()
        mission.start()
        self.enter_chase(mission, cx=0.0, range_m=1.4)
        for cx in (0.0, 0.1, 0.3, 0.6, 0.9, 1.0):
            out = self.tick(mission, beacon=_beacon(cx=cx), range_m=1.4)
            self.assertEqual(out["phase"], "CHASE")
            self.assertGreaterEqual(out["vx"], 0.0)
            self.assertLessEqual(out["vx"] + abs(out["wz"]) * 0.05, 1.6 + 1e-9)

        # The wheel-speed cap actually binds when chase_speed is raised.
        fast = HuntMission({"chase_speed": 4.0})
        fast.start()
        self.enter_chase(fast, cx=0.0, range_m=1.4)
        out = self.tick(fast, beacon=_beacon(cx=0.0), range_m=1.4)
        self.assertAlmostEqual(out["vx"], 1.6 - 0.03, places=6)
        for cx in (0.0, 0.5, 1.0):
            out = self.tick(fast, beacon=_beacon(cx=cx), range_m=1.4)
            self.assertLessEqual(out["vx"] + abs(out["wz"]) * 0.05, 1.6 + 1e-9)

    def test_sprint_during_chase_and_capture(self):
        mission = HuntMission()
        beacon = _beacon()
        out = self.tick(mission)
        self.assertFalse(out["sprint"])
        mission.start()
        seen = set()
        out = self.tick(mission, mode="HEXAPOD_WALK")
        self.assertEqual(out["phase"], "SCAN")
        self.assertFalse(out["sprint"])
        seen.add("SCAN")
        out = self.tick(mission, beacon=beacon, range_m=0.9)
        self.assertEqual(out["phase"], "CHASE")
        self.assertTrue(out["sprint"])
        seen.add("CHASE")
        for _ in range(3):
            out = self.tick(mission, beacon=beacon, range_m=0.9)
            self.assertEqual(out["phase"], "CHASE")
            self.assertTrue(out["sprint"])
        out = self.tick(mission, beacon=beacon, range_m=0.9)
        self.assertEqual(out["phase"], "CAPTURE")
        self.assertTrue(out["sprint"])
        self.assertFalse(out["done"])
        seen.add("CAPTURE")
        rounds = 0
        while mission.active and rounds < 40:
            out = self.tick(mission, beacon=beacon, range_m=0.9)
            rounds += 1
        self.assertEqual(out["phase"], "DONE")
        self.assertFalse(out["sprint"])
        self.assertTrue(out["done"])
        seen.add("DONE")
        self.assertEqual(seen, {"SCAN", "CHASE", "CAPTURE", "DONE"})

    def _run_chase(self, cx=0.0, range_m=0.9, ticks=4, cy=0.0, area=0.02):
        mission = HuntMission()
        mission.start()
        self.enter_chase(mission, cx=cx, range_m=range_m, area=area)
        beacon = _beacon(cx=cx, cy=cy, area=area)
        out = None
        for _ in range(ticks):
            out = self.tick(mission, beacon=beacon, range_m=range_m)
            if out["phase"] == "CAPTURE":
                break
        return mission, out

    def test_capture_requires_range_alignment_and_hold(self):
        # Close and aligned, but held only 0.15 s: not captured yet.
        mission, out = self._run_chase(cx=0.0, range_m=0.9, ticks=3)
        self.assertEqual(out["phase"], "CHASE")
        self.assertEqual(mission.phase, "CHASE")
        self.assertFalse(mission.captured)
        self.assertAlmostEqual(mission.capture_t, 0.15, places=6)

        # The fourth 0.05 s tick reaches the 0.20 s hold: capture fires.
        mission, out = self._run_chase(cx=0.0, range_m=0.9, ticks=4)
        self.assertEqual(out["phase"], "CAPTURE")
        self.assertEqual(mission.phase, "CAPTURE")
        self.assertTrue(mission.captured)
        self.assertEqual(out["vx"], 0.0)
        self.assertEqual(out["wz"], 0.0)
        self.assertIsNone(out["morph"])
        self.assertTrue(out["sprint"])

        # Alignment boundary.
        mission, out = self._run_chase(cx=0.18, range_m=0.9, ticks=4)
        self.assertEqual(out["phase"], "CAPTURE")
        mission, out = self._run_chase(cx=-0.18, range_m=0.9, ticks=4)
        self.assertEqual(out["phase"], "CAPTURE")
        for cx in (0.19, -0.19, 0.4):
            mission, out = self._run_chase(cx=cx, range_m=0.9, ticks=12)
            self.assertEqual(out["phase"], "CHASE")
            self.assertFalse(mission.captured)
            self.assertEqual(mission.capture_t, 0.0)

        # Range boundary: 1.25 m captures after the hold, 1.26 m and 1.4 m never do.
        mission, out = self._run_chase(cx=0.0, range_m=1.25, ticks=4)
        self.assertEqual(out["phase"], "CAPTURE")
        for range_m in (1.26, 1.4, 1.5):
            mission, out = self._run_chase(cx=0.0, range_m=range_m, ticks=12)
            self.assertEqual(out["phase"], "CHASE")
            self.assertFalse(mission.captured)
            self.assertEqual(mission.capture_t, 0.0)

        # A bad range reading is ignored (no area fallback here) and never captures.
        mission = HuntMission()
        mission.start()
        self.enter_chase(mission, cx=0.0, range_m=1.4)
        beacon = _beacon(cx=0.0, area=0.0)
        for _ in range(12):
            out = self.tick(mission, beacon=beacon, range_m=9.0)
        self.assertEqual(out["phase"], "CHASE")
        self.assertFalse(mission.captured)
        self.assertIsNone(mission.range_m)

    def test_area_fallback_when_range_missing(self):
        expected = math.sqrt(0.069 / 0.10)
        mission = HuntMission()
        mission.start()
        self.tick(mission)
        beacon = _beacon(cx=0.0, area=0.10)
        out = self.tick(mission, beacon=beacon)
        self.assertAlmostEqual(mission.range_m, expected, places=6)
        self.assertAlmostEqual(out["range"], expected, places=6)
        self.assertEqual(out["phase"], "CHASE")
        for _ in range(3):
            out = self.tick(mission, beacon=beacon)
            self.assertEqual(out["phase"], "CHASE")
            self.assertFalse(mission.captured)
        out = self.tick(mission, beacon=beacon)
        self.assertEqual(out["phase"], "CAPTURE")
        self.assertTrue(mission.captured)

        # Out-of-range or non-finite readings fall back to the area estimate.
        for bad in (9.0, 0.10, float("nan")):
            mission = HuntMission()
            mission.start()
            self.tick(mission)
            self.tick(mission, beacon=_beacon(cx=0.0, area=0.10), range_m=bad)
            self.assertAlmostEqual(mission.range_m, expected, places=6)

        # Missing range and unusable area: no estimate, so no capture.
        mission = HuntMission()
        mission.start()
        self.tick(mission)
        out = self.tick(mission, beacon=_beacon(cx=0.0, area=0.0))
        self.assertEqual(out["phase"], "CHASE")
        self.assertIsNone(mission.range_m)
        self.assertIsNone(out["range"])
        for _ in range(10):
            out = self.tick(mission, beacon=_beacon(cx=0.0, area=0.0), range_m=9.0)
        self.assertEqual(out["phase"], "CHASE")
        self.assertFalse(mission.captured)
        self.assertIsNone(mission.range_m)

    def test_lost_target_grace_in_chase(self):
        mission = HuntMission()
        mission.start()
        self.enter_chase(mission, cx=0.3, range_m=1.4)
        out = self.tick(mission, beacon=_beacon(cx=0.3), range_m=1.4)
        self.assertAlmostEqual(out["wz"], -0.66, places=6)
        steering = mission.last_wz
        self.assertAlmostEqual(steering, -0.66, places=6)

        # 8 * 0.05 s = 0.39999999999999997 s < 0.40 s: still chasing on the last steering.
        for _ in range(8):
            out = self.tick(mission, mode="WHEEL_ROVER")
            self.assertEqual(out["phase"], "CHASE")
            self.assertIsNone(out["morph"])
            self.assertTrue(out["sprint"])
            self.assertAlmostEqual(out["vx"], 0.25 * 1.4, places=6)
            self.assertAlmostEqual(out["wz"], steering, places=6)
        self.assertLess(mission.lost_t, mission.lost_grace_s)
        self.assertFalse(mission.captured)

        out = self.tick(mission, mode="WHEEL_ROVER")
        self.assertEqual(out["phase"], "SCAN")
        self.assertEqual(mission.phase, "SCAN")
        self.assertEqual(out["morph"], "HEXAPOD_WALK")
        self.assertEqual(out["vx"], 0.0)
        self.assertEqual(out["wz"], 0.0)
        self.assertFalse(out["sprint"])
        self.assertEqual(mission.lost_t, 0.0)
        self.assertEqual(mission.capture_t, 0.0)
        out = self.tick(mission, mode="HEXAPOD_WALK")
        self.assertEqual(out["phase"], "SCAN")
        self.assertAlmostEqual(out["wz"], 1.3, places=6)

        # With no steering recorded yet, the lost tick drives straight ahead.
        mission = HuntMission()
        mission.start()
        self.enter_chase(mission, cx=0.5, range_m=1.4)
        self.assertEqual(mission.last_wz, 0.0)
        out = self.tick(mission, mode="WHEEL_ROVER")
        self.assertEqual(out["phase"], "CHASE")
        self.assertAlmostEqual(out["vx"], 0.25 * 1.4, places=6)
        self.assertAlmostEqual(out["wz"], 0.0, places=6)

    def test_capture_commits_and_finishes(self):
        mission = HuntMission()
        mission.start()
        beacon = _beacon()
        out = self.to_capture(mission)
        self.assertAlmostEqual(mission.capture_phase_t, 0.0, places=6)
        self.assertTrue(mission.captured)
        self.assertTrue(mission.locked)
        self.assertTrue(mission.active)
        self.assertEqual(out["phase"], "CAPTURE")
        self.assertTrue(out["sprint"])
        self.assertEqual(out["vx"], 0.0)
        self.assertEqual(out["wz"], 0.0)

        for _ in range(3):
            out = self.tick(mission, beacon=beacon, range_m=0.9)
            self.assertEqual(out["phase"], "CAPTURE")
            self.assertTrue(mission.active)
            self.assertTrue(out["sprint"])
            self.assertEqual(out["vx"], 0.0)
            self.assertEqual(out["wz"], 0.0)
        self.assertAlmostEqual(mission.capture_phase_t, 0.15, places=6)

        rounds = 0
        while mission.active and rounds < 40:
            out = self.tick(mission, beacon=beacon, range_m=0.9)
            rounds += 1
        self.assertGreaterEqual(mission.capture_phase_t, mission.capture_commit_s - 1e-9)
        self.assertEqual(out["phase"], "DONE")
        self.assertEqual(mission.phase, "DONE")
        self.assertTrue(mission.captured)
        self.assertTrue(mission.locked)
        self.assertFalse(mission.active)
        self.assertTrue(out["done"])
        self.assertFalse(out["active"])
        self.assertFalse(out["sprint"])
        self.assertIsNone(out["morph"])
        self.assertEqual(out["vx"], 0.0)
        self.assertEqual(out["wz"], 0.0)

        # DONE is terminal.
        out = self.tick(mission, beacon=beacon, range_m=0.9)
        self.assertEqual(out["phase"], "DONE")
        self.assertTrue(out["done"])
        self.assertFalse(out["active"])
        self.assertIsNone(out["morph"])

    def test_abort_and_start_reset(self):
        mission = HuntMission()
        mission.start()
        self.tick(mission)
        mission.abort()
        self.assertEqual(mission.phase, "ABORTED")
        self.assertFalse(mission.active)
        out = self.tick(mission, beacon=_beacon())
        self.assertEqual(out["phase"], "ABORTED")
        self.assertFalse(out["active"])
        self.assertEqual(out["vx"], 0.0)
        self.assertEqual(out["wz"], 0.0)
        self.assertIsNone(out["morph"])
        self.assertFalse(out["sprint"])
        self.assertFalse(out["done"])

        # Complete a capture, then start over: every flag and timer resets.
        mission = HuntMission()
        mission.start()
        self.to_capture(mission)
        for _ in range(25):
            out = self.tick(mission, beacon=_beacon(), range_m=0.9)
        self.assertEqual(mission.phase, "DONE")
        self.assertTrue(mission.locked)
        self.assertTrue(mission.captured)
        self.assertEqual(mission.range_m, 0.9)
        mission.start()
        self.assertEqual(mission.phase, "SCAN")
        self.assertTrue(mission.active)
        self.assertTrue(mission.started)
        self.assertFalse(mission.captured)
        self.assertFalse(mission.locked)
        self.assertIsNone(mission.range_m)
        for name in ("lost_t", "capture_t", "capture_phase_t", "hold_t", "lock_t", "last_wz"):
            self.assertEqual(getattr(mission, name), 0.0, name)
        out = self.tick(mission, mode="HEXAPOD_WALK")
        self.assertEqual(out["phase"], "SCAN")
        self.assertAlmostEqual(out["wz"], 1.3, places=6)
        self.assertTrue(out["active"])

    def test_spec_override(self):
        mission = HuntMission({"capture_range_m": 2.0, "chase_speed": 1.0})
        self.assertEqual(mission.capture_range_m, 2.0)
        self.assertEqual(mission.chase_speed, 1.0)
        self.assertEqual(mission.capture_hold_s, 0.20)
        self.assertEqual(mission.search_wz, 1.3)
        self.assertEqual(mission.kind, "hunt")
        mission.start()
        self.tick(mission)
        self.tick(mission, beacon=_beacon(cx=0.0), range_m=1.5)
        for _ in range(3):
            out = self.tick(mission, beacon=_beacon(cx=0.0), range_m=1.5)
            self.assertEqual(out["phase"], "CHASE")
            self.assertAlmostEqual(out["vx"], 1.0, places=6)
        out = self.tick(mission, beacon=_beacon(cx=0.0), range_m=1.5)
        self.assertEqual(out["phase"], "CAPTURE")
        self.assertTrue(mission.captured)

    def test_beacon_detected_flag_and_clamping(self):
        mission = HuntMission()
        mission.start()
        self.tick(mission)
        out = self.tick(mission, detected=True)
        self.assertEqual(out["phase"], "CHASE")
        self.assertEqual(out["morph"], "WHEEL_ROVER")
        self.assertIsNone(mission.range_m)
        out = self.tick(mission, detected=True)
        self.assertEqual(out["phase"], "CHASE")
        self.assertAlmostEqual(out["vx"], 1.4, places=6)
        self.assertAlmostEqual(out["wz"], 0.0, places=6)
        self.assertIsNone(mission.range_m)

        # A detected flag without a detected beacon dict reads cx/cy/area as zero.
        mission = HuntMission()
        mission.start()
        self.tick(mission)
        off = {"detected": False, "cx_norm": 0.7, "cy_norm": 0.3, "area_ratio": 0.2}
        self.tick(mission, detected=True, beacon=off)
        out = self.tick(mission, detected=True, beacon=off)
        self.assertEqual(out["phase"], "CHASE")
        self.assertAlmostEqual(out["wz"], 0.0, places=6)
        self.assertIsNone(mission.range_m)

        # cx outside [-1, 1] is clamped before steering.
        mission = HuntMission({"turn_gain": 5.0, "turn_limit": 3.0})
        mission.start()
        self.enter_chase(mission, cx=9.0, range_m=1.4)
        out = self.tick(mission, beacon=_beacon(cx=9.0), range_m=1.4)
        self.assertAlmostEqual(out["wz"], -3.0, places=6)

    def test_capstone_compatibility(self):
        mission = CapstoneMission()
        self.assertEqual(mission.kind, "capstone")
        mission.start()
        self.assertEqual(mission.phase, "S1_WHEEL_SPRINT")
        # Old 5-argument positional call.
        out = mission.update(0.1, 0.0, "WHEEL_ROVER", False)
        self.assertEqual(out["phase"], "S1_WHEEL_SPRINT")
        self.assertAlmostEqual(out["vx"], 0.75, places=6)
        self.assertIsNone(out["morph"])
        # New 7-argument call shape; hunts inputs are ignored.
        out = mission.update(0.1, 0.0, "WHEEL_ROVER", False, True, _beacon(), 0.5)
        self.assertEqual(out["phase"], "S1_WHEEL_SPRINT")
        self.assertAlmostEqual(out["vx"], 0.75, places=6)
        self.assertFalse(out["terrain"])
        self.assertFalse(out["done"])
        out = mission.update(0.1, 0.0, "HEXAPOD_WALK", False, beacon_detected=True,
                             beacon=_beacon(), range_m=0.5)
        self.assertEqual(out["phase"], "S1_WHEEL_SPRINT")
        self.assertEqual(out["vx"], 0.0)
        self.assertEqual(out["wz"], 0.0)
        self.assertEqual(out["morph"], "WHEEL_ROVER")


if __name__ == "__main__":
    unittest.main()

