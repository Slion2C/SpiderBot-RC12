"""Pure-Python "hunt" mission state machine for the morph arena.

The mission chases a beacon, captures it, holds position in sentry mode and
locks the gimbal on the target. It never imports Webots: the controller feeds
dt, odometry x, morph mode/busy, the beacon detection and an optional range
reading, and the state machine answers with a velocity/morph request.

Phases: IDLE -> SCAN -> CHASE -> CAPTURE -> DONE (or ABORTED).

SCAN turns in place with the legs (the skid-steer wheels cannot spin in place),
CHASE morphs to wheels and runs the target down, CAPTURE fires the net while
still moving and then brakes. There is no gimbal/lock phase: the net itself is
the capture, matching Bit's hunting spider.

Transitions take effect on the following update call. The tick that fires a
transition always returns zero velocity and the morph request for the next
phase; the next phase starts driving on the following tick.
"""
import math


DEFAULTS = {
    "search_wz": 1.3,
    "chase_speed": 1.4,
    "turn_gain": 2.2,
    "turn_limit": 3.0,
    "speed_floor": 0.35,
    "capture_range_m": 1.25,
    "capture_cx": 0.18,
    "capture_hold_s": 0.20,
    "capture_commit_s": 0.90,
    "capture_area": 0.04,
    "lost_grace_s": 0.40,
    "lock_cx": 0.06,
    "lock_cy": 0.12,
    "lock_hold_s": 0.70,
    "hold_timeout_s": 3.0,
    "sprint_accel_rad_s2": 90,
    "camera_period_ms": 64,
    "wheel_max_mps": 1.6,
    "wheel_track": 0.10,
    "area_coeff": 0.069,
    "range_min_m": 0.15,
    "range_max_m": 1.5,
}


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


def _limit(value, limit):
    return clamp(value, -limit, limit)


class HuntMission:
    kind = "hunt"

    def __init__(self, spec=None):
        params = dict(DEFAULTS)
        if spec:
            params.update(spec)
        for name in DEFAULTS:
            setattr(self, name, params[name])
        self.phase = "IDLE"
        self.active = False
        self.started = False
        self.captured = False
        self.locked = False
        self.range_m = None
        self._reset_timers()

    def _reset_timers(self):
        self.lost_t = 0.0
        self.capture_t = 0.0
        self.capture_phase_t = 0.0
        self.hold_t = 0.0
        self.lock_t = 0.0
        self.last_wz = 0.0

    def start(self):
        self.phase = "SCAN"
        self.active = True
        self.started = True
        self.captured = False
        self.locked = False
        self.range_m = None
        self._reset_timers()

    def abort(self):
        self.phase = "ABORTED"
        self.active = False

    def update(self, dt, x, morph_mode, morph_busy, beacon_detected=False,
               beacon=None, range_m=None):
        dt = float(dt)
        detected, cx, cy, area = self._sense(beacon_detected, beacon)
        self.range_m = self._estimate_range(range_m, area)
        if not self.active:
            return self._out(0.0, 0.0, None)
        if self.phase == "SCAN":
            return self._scan(detected, morph_mode, morph_busy)
        if self.phase == "CHASE":
            return self._chase(dt, detected, cx, area, morph_mode, morph_busy)
        if self.phase == "CAPTURE":
            return self._capture(dt)
        self.active = False
        return self._out(0.0, 0.0, None)

    def _sense(self, beacon_detected, beacon):
        detected = bool(beacon_detected)
        cx = cy = area = 0.0
        if isinstance(beacon, dict) and beacon.get("detected"):
            detected = True
            cx = clamp(float(beacon.get("cx_norm", 0.0)), -1.0, 1.0)
            cy = clamp(float(beacon.get("cy_norm", 0.0)), -1.0, 1.0)
            area = float(beacon.get("area_ratio", 0.0))
        return detected, cx, cy, area

    def _estimate_range(self, range_m, area):
        if range_m is not None:
            try:
                candidate = float(range_m)
            except (TypeError, ValueError, OverflowError):
                candidate = None
            # A reading pinned at the sensor's maximum is "nothing on the beam"
            # (e.g. the target is off-axis), not a 1.5 m target: fall back to the
            # camera area estimate so close-range slowdown/capture still work.
            if candidate is not None and math.isfinite(candidate) \
                    and self.range_min_m <= candidate < self.range_max_m - 0.02:
                return candidate
        if area > 1e-5:
            return math.sqrt(self.area_coeff / area)
        return None

    def _scan(self, detected, morph_mode, morph_busy):
        if detected:
            self.phase = "CHASE"
            return self._out(0.0, 0.0, "WHEEL_ROVER")
        # The 4-wheel skid base cannot spin in place (wheelbase > track), so the
        # search turn is done on the legs before morphing to wheels.
        if morph_mode == "HEXAPOD_WALK" and not morph_busy:
            return self._out(0.0, self.search_wz, "HEXAPOD_WALK")
        return self._out(0.0, 0.0, "HEXAPOD_WALK")

    def _chase(self, dt, detected, cx, area, morph_mode, morph_busy):
        if morph_mode != "WHEEL_ROVER" or morph_busy:
            self.capture_t = 0.0
            return self._out(0.0, 0.0, "WHEEL_ROVER")
        if not detected:
            self.lost_t += dt
            if self.lost_t >= self.lost_grace_s:
                self.phase = "SCAN"
                self.lost_t = 0.0
                self.capture_t = 0.0
                return self._out(0.0, 0.0, "HEXAPOD_WALK")
            steering = 0.0 if self.last_wz is None else self.last_wz
            return self._out(0.25 * self.chase_speed, steering, None)
        self.lost_t = 0.0
        wz = _limit(-self.turn_gain * cx, self.turn_limit)
        factor = clamp(1.0 - 0.6 * abs(cx), self.speed_floor, 1.0)
        # Ease off when very close so a zig-zagging target is not overrun while
        # the camera/centroid is still catching up.
        if self.range_m is not None:
            factor *= clamp((self.range_m - 0.75) / 0.50, 0.30, 1.0)
        vx_des = self.chase_speed * factor
        vx = max(0.0, min(vx_des, self.wheel_max_mps - abs(wz) * self.wheel_track / 2.0 - 0.03))
        self.last_wz = wz
        close = ((self.range_m is not None and self.range_m <= self.capture_range_m)
                 or (self.range_m is None and area >= self.capture_area))
        if close and abs(cx) <= self.capture_cx:
            self.capture_t += dt
        else:
            self.capture_t = 0.0
        if self.capture_t >= self.capture_hold_s - 1e-9:
            self.captured = True
            self.locked = True
            self.phase = "CAPTURE"
            self.capture_phase_t = 0.0
            return self._out(0.0, 0.0, None)
        return self._out(vx, wz, None)

    def _capture(self, dt):
        # Net fired; brake with the wheels and finish once the cast has committed.
        self.capture_phase_t += dt
        if self.capture_phase_t >= self.capture_commit_s:
            self.phase = "DONE"
            self.active = False
        return self._out(0.0, 0.0, None)

    def _out(self, vx, wz, morph):
        return {
            "active": self.active,
            "phase": self.phase,
            "vx": float(vx),
            "wz": float(wz),
            "morph": morph,
            "terrain": False,
            "done": self.phase == "DONE",
            "sprint": self.phase in ("CHASE", "CAPTURE"),
            "range": self.range_m,
        }
