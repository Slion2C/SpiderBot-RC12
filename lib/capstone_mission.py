"""Odometry-triggered capstone script for capstone_morph_arena.

Stages use the body estimate and the beacon detector. They never read a
Supervisor pose. A manual abort freezes the script and drops the velocity.
"""


class CapstoneMission:
    def __init__(self):
        self.phase = "IDLE"
        self.active = False
        self.saw_wave = False
        self.beacon_time = 0.0
        self.started = False

    def start(self):
        self.phase = "S1_WHEEL_SPRINT"
        self.active = True
        self.started = True
        self.saw_wave = False
        self.beacon_time = 0.0

    def abort(self):
        if not self.active and self.phase in ("IDLE", "DONE", "ABORTED"):
            self.phase = "ABORTED"
            self.active = False
            return
        self.phase = "ABORTED"
        self.active = False

    def update(self, dt, x, morph_mode, morph_busy, beacon_detected=False):
        if not self.active:
            return self._out(0.0, 0.0, None, False)
        x = float(x)
        beacon_detected = bool(beacon_detected)
        if self.phase == "S1_WHEEL_SPRINT":
            # Arch mouth is x=2.00. 22 rad/s^2 stops 0.75 m/s in about 0.64 m,
            # so the switch is at 1.20 m rather than 1.50 m.
            if x >= 1.20 and morph_mode == "WHEEL_ROVER" and not morph_busy:
                self.phase = "S2_TUNNEL_PASS"
            else:
                return self._drive("WHEEL_ROVER", morph_mode, morph_busy, 0.75, 0.0)
        if self.phase == "S2_TUNNEL_PASS":
            # Arch ends at x=2.80. Exit at 3.10, before a front foot can reach
            # the step face at x=3.54. Crawl has no depth map while the mast is folded.
            if x >= 3.10 and morph_mode == "STEALTH_CRAWL" and not morph_busy:
                self.phase = "S3_TERRAIN_CLIMB"
            else:
                return self._drive("STEALTH_CRAWL", morph_mode, morph_busy, 0.10, 0.0)
        if self.phase == "S3_TERRAIN_CLIMB":
            if x >= 5.15 and morph_mode == "HEXAPOD_WALK" and not morph_busy:
                self.phase = "S4_SENTRY_SEARCH"
            else:
                out = self._drive("HEXAPOD_WALK", morph_mode, morph_busy, 0.06, 0.0)
                out["terrain"] = morph_mode == "HEXAPOD_WALK" and not morph_busy
                out["terrain_gait"] = "wave"
                return out
        if self.phase == "S4_SENTRY_SEARCH":
            if morph_mode == "SENTRY_GIMBAL" and not morph_busy and beacon_detected:
                self.beacon_time += float(dt)
            else:
                self.beacon_time = 0.0
            if self.beacon_time >= 0.8:
                self.phase = "S5_WAVE_COMPLETE"
            else:
                return self._drive("SENTRY_GIMBAL", morph_mode, morph_busy, 0.0, 0.0)
        if self.phase == "S5_WAVE_COMPLETE":
            if morph_mode == "WAVE_GREET":
                self.saw_wave = True
            if self.saw_wave and morph_mode == "HEXAPOD_WALK" and not morph_busy:
                self.phase = "DONE"
                self.active = False
                return self._out(0.0, 0.0, None, False)
            return self._drive("WAVE_GREET", morph_mode, morph_busy, 0.0, 0.0)
        self.active = False
        return self._out(0.0, 0.0, None, False)

    def _drive(self, wanted, morph_mode, morph_busy, vx, wz):
        ready = morph_mode == wanted and not morph_busy
        return self._out(vx if ready else 0.0, wz if ready else 0.0, None if ready else wanted, False)

    def _out(self, vx, wz, morph, terrain):
        return {
            "active": self.active,
            "phase": self.phase,
            "vx": vx,
            "wz": wz,
            "morph": morph,
            "terrain": terrain,
            "done": self.phase == "DONE",
        }
