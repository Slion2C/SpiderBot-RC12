"""Odometry-triggered capstone script for capstone_morph_arena.

Stages use the body estimate and the beacon detector. They never read a
Supervisor pose. A manual abort freezes the script and drops the velocity.
"""


class CapstoneMission:
    kind = "capstone"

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

    def update(self, dt, x, morph_mode, morph_busy, beacon_detected=False,
               beacon=None, range_m=None):
        # beacon / range_m are accepted so the controller can drive either
        # mission kind with one call shape; the capstone script ignores them.
        if not self.active:
            return self._out(0.0, 0.0, None, False)
        x = float(x)
        beacon_detected = bool(beacon_detected)
        if self.phase == "S1_WHEEL_SPRINT":
            # Robot spawns at world x=0.35 (odometry x=0). Arch mouth is world x=2.00
            # (odometry x=1.65); 22 rad/s^2 stops 0.75 m/s in ~0.64 m, so braking at
            # odometry x=0.80 stops cleanly at world x~1.79 m in front of the arch.
            if x >= 0.80 and morph_mode == "WHEEL_ROVER" and not morph_busy:
                self.phase = "S2_TUNNEL_PASS"
            else:
                return self._drive("WHEEL_ROVER", morph_mode, morph_busy, 0.75, 0.0)
        if self.phase == "S2_TUNNEL_PASS":
            # Arch ends at world x=2.80 (odometry x=2.45). The rear feet trail the body
            # by ~0.13 m, so unfolding at odometry 2.65 left the rear leg snagging the
            # arch end. Exit at odometry 2.85 (world x~3.20): clear of the arch and
            # still ~34 cm ahead of the step face at world x=3.54.
            if x >= 2.85 and morph_mode == "STEALTH_CRAWL" and not morph_busy:
                self.phase = "S3_TERRAIN_CLIMB"
            else:
                return self._drive("STEALTH_CRAWL", morph_mode, morph_busy, 0.14, 0.0)
        if self.phase == "S3_TERRAIN_CLIMB":
            # Stop for the sentry post by the *measured* beacon distance, not by
            # odometry: the interactive run reads ~0.2 m ahead of the headless one,
            # and an odometry trigger parked the robot on the last step (x~4.95).
            # The front range sensor is at body x+0.127 and the beacon face is at
            # 6.10, so range <= 0.57 puts the body at world x~5.40, fully on the
            # carpet and 0.75 m from the beacon. x>=5.65 is only a fallback for a
            # lost range/detection.
            on_post = (range_m is not None and range_m <= 0.57 and beacon_detected)
            if morph_mode == "HEXAPOD_WALK" and not morph_busy and (on_post or x >= 5.65):
                self.phase = "S4_SENTRY_SEARCH"
            else:
                out = self._drive("HEXAPOD_WALK", morph_mode, morph_busy, 0.088, 0.0)
                out["terrain"] = morph_mode == "HEXAPOD_WALK" and not morph_busy
                out["terrain_gait"] = "wave"
                return out
        if self.phase == "S4_SENTRY_SEARCH":
            if morph_mode == "SENTRY_GIMBAL" and not morph_busy and beacon_detected:
                self.beacon_time += float(dt)
            else:
                self.beacon_time = 0.0
            if self.beacon_time >= 0.55:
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
            if not self.saw_wave and morph_mode == "SENTRY_GIMBAL":
                # The sentry gimbal can unload a foot at the terrain edge, and the wave
                # gate requires all six feet loaded. Level back to hexapod first, then
                # request the wave; the gate is re-evaluated from the level stance.
                return self._drive("HEXAPOD_WALK", morph_mode, morph_busy, 0.0, 0.0)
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
