"""Four-mode morph state machine. No Supervisor pose and no Webots devices.

The controller calls `request` from a key or a packet, then `update` every
8 ms tick. Joint overrides are absolute radians. `height_override` uses the
same convention as BodyController: body_z = height + foot_radius.
"""
import math

from frames import to_local
from kinematics import LEGS, body_to_leg, inverse, neutral, support_point


MODES = ("HEXAPOD_WALK", "WHEEL_ROVER", "STEALTH_CRAWL", "SENTRY_GIMBAL", "WAVE_GREET")
WHEELS = ("FL", "FR", "RL", "RR")


def quintic(u):
    u = 0.0 if u < 0.0 else (1.0 if u > 1.0 else u)
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _clamp(value, limit):
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


class MorphController:
    def __init__(self, cfg, morph):
        self.cfg = cfg
        self.morph = morph
        self.mode = "HEXAPOD_WALK"
        self.phase = "IDLE"
        self.phase_t = 0.0
        self.phase_duration = 0.0
        self.busy = False
        self.chain = []
        self.pending = None
        self.reject_reason = ""
        self.trace = ["HEXAPOD_WALK"]
        self.height_override = None
        self.mast_target = float(morph.get("mast_up_rad", 0.0))
        self.joint_override = None
        self.fr_override = None
        self.rpy_offset = (0.0, 0.0, 0.0)
        self.xy_offset = (0.0, 0.0)
        self.freeze_velocity = False
        self.speed_cap = None
        self.wheel_accel_override = None
        self.gait_edge = None
        self.wheel_omega = {name: 0.0 for name in WHEELS}
        self._wheel_now = {name: 0.0 for name in WHEELS}
        self.reanchor_pending = False
        self.scan_t = 0.0
        self.sentry_state = "IDLE"
        self._gimbal_rpy = [0.0, 0.0, 0.0]
        self._manual_rpy = [0.0, 0.0, 0.0]
        self._manual_hold = 0.0
        self._lock_rpy = [0.0, 0.0]
        self._origin_rpy = (0.0, 0.0, 0.0)
        self._origin_joints = None
        self._origin_height = cfg["stance_height"]
        self._origin_mast = 0.0
        self._origin_fr = None
        self.fold_targets = self.fold_joint_targets()
        self.unfold_targets = self._unfold_targets()
        self._validate_targets(self.fold_targets)
        self._validate_targets(self.unfold_targets)

    def fold_joint_targets(self):
        spec = self.morph["fold_joints"]
        pitch = float(spec["hip_pitch"])
        knee = float(spec["knee_pitch"])
        sweep = float(spec["hip_yaw_sweep"])
        targets = {}
        for leg in LEGS:
            if leg[0] == "F":
                yaw = -sweep if leg[1] == "L" else sweep
            elif leg[0] == "R":
                yaw = sweep if leg[1] == "L" else -sweep
            else:
                yaw = 0.0
            targets[leg] = [yaw, pitch, knee]
        return targets

    def jack_stance_feet(self, position, rpy):
        """Nominal stance soles in the world, pressed onto z=0.

        A measured sole can slide inside the coxa radius while the chassis is
        still on the wheels. Inverse kinematics then rolls the jack back and
        the body never stands. The designed footprint stays reachable.
        """
        feet = {}
        for leg in LEGS:
            home = neutral(leg, self.cfg)
            world = to_local([home[0], home[1], -float(position[2])], position, rpy)
            feet[leg] = [world[0], world[1], 0.0]
        return feet

    def _unfold_targets(self):
        # Feet sit just above the wheel contact line so they clear the ground
        # while the chassis is still resting on the wheels.
        foot_z = -(float(self.morph["wheel_body_z"]) - self.cfg["foot_radius"]) + 0.018
        targets = {}
        for leg in LEGS:
            home = neutral(leg, self.cfg)
            targets[leg] = inverse(body_to_leg([home[0], home[1], foot_z], leg, self.cfg), self.cfg)
        return targets

    def _validate_targets(self, targets):
        for leg, angles in targets.items():
            for angle, (low, high) in zip(angles, self.cfg["joint_limits_deg"]):
                if not math.radians(low) - 1e-6 <= angle <= math.radians(high) + 1e-6:
                    raise ValueError(f"{leg} joint {angle} outside limits")

    def wheel_height(self):
        return float(self.morph["wheel_body_z"]) - self.cfg["foot_radius"]

    def differential(self, vx, wz):
        radius = float(self.morph["wheel_radius"])
        track = float(self.morph["wheel_track"])
        limit = float(self.morph["wheel_max_speed"])
        left = _clamp((float(vx) - float(wz) * track / 2.0) / radius, limit)
        right = _clamp((float(vx) + float(wz) * track / 2.0) / radius, limit)
        return left, right

    def sentry_rpy(self, t, beacon=None):
        spec = self.morph["sentry"]
        roll_lim = float(spec["roll_amp"])
        pitch_lim = float(spec["pitch_amp"])
        yaw_lim = float(spec["yaw_amp"])
        if beacon and beacon.get("detected"):
            pitch = _clamp(0.25 * float(beacon.get("cy_norm", 0.0)), pitch_lim)
            yaw = _clamp(-0.35 * float(beacon.get("cx_norm", 0.0)), yaw_lim)
            return (0.0, pitch, yaw)
        period = max(0.5, float(spec["period_s"]))
        omega = 2.0 * math.pi / period
        roll = 0.45 * roll_lim * math.sin(omega * t)
        pitch = 0.75 * pitch_lim * math.sin(omega * t)
        yaw = yaw_lim * math.sin(0.5 * omega * t)
        return (roll, pitch, yaw)

    def reset_sentry_aim(self):
        """Clear manual gimbal hold and return immediately to auto scan/target-lock."""
        self._manual_hold = 0.0
        self._manual_rpy = [0.0, 0.0, 0.0]

    def request(self, mode, sensors=None):
        sensors = sensors or {}
        if mode not in MODES:
            self.reject_reason = "mode"
            return False
        if self.busy and mode != self.pending:
            self.reject_reason = "busy"
            return False
        if self.busy and mode == self.pending:
            self.reject_reason = ""
            return True
        if mode == self.mode and self.phase == "IDLE":
            self.reject_reason = ""
            return True
        if not self._gate(mode, sensors):
            return False
        phases = self._route(mode)
        self.reject_reason = ""
        # The wave gesture is a transient mode and always returns to hexapod.
        self.pending = "HEXAPOD_WALK" if mode == "WAVE_GREET" else mode
        self.chain = list(phases)
        self.busy = True
        self._start_next(sensors)
        return True

    def _contact_count(self, sensors):
        contacts = sensors.get("contacts", 0)
        if isinstance(contacts, dict):
            return sum(1 for value in contacts.values() if value)
        return int(contacts)

    def _gate(self, mode, sensors):
        tilt = float(sensors.get("tilt", 0.0))
        speed = abs(float(sensors.get("speed", 0.0)))
        wheel_speed = abs(float(sensors.get("wheel_speed", 0.0)))
        swinging = bool(sensors.get("swinging", False))
        gate = self.morph["gate"]
        max_tilt = math.radians(float(gate["max_tilt_deg"]))
        entering_wheel = mode == "WHEEL_ROVER" and self.mode != "WHEEL_ROVER"
        leaving_wheel = self.mode == "WHEEL_ROVER" and mode != "WHEEL_ROVER"
        if leaving_wheel and wheel_speed > float(gate["max_wheel_speed"]):
            self.reject_reason = "wheel_speed"
            return False
        # The chassis is still sliding after the wheels have been commanded to
        # stop. Deploying the legs during that coast trips the contact probe.
        if leaving_wheel and speed > float(gate["max_speed"]):
            self.reject_reason = "speed"
            return False
        if entering_wheel or mode == "WAVE_GREET":
            if tilt >= max_tilt:
                self.reject_reason = "tilt"
                return False
            if self._contact_count(sensors) < int(gate["min_feet"]):
                self.reject_reason = "contacts"
                return False
            if swinging:
                self.reject_reason = "swinging"
                return False
            if speed > float(gate["max_speed"]):
                self.reject_reason = "speed"
                return False
        if mode == "WAVE_GREET" and not self._support_ok(sensors):
            self.reject_reason = "support_margin"
            return False
        return True

    def _support_ok(self, sensors):
        feet = sensors.get("feet")
        com = sensors.get("com")
        if not feet or com is None:
            return False
        shift = self.morph["wave"]["com_shift"]
        margin = float(self.morph["wave"]["margin_m"])
        points = [feet[leg] for leg in feet if leg != "FR"]
        if len(points) < 3:
            return False
        desired = [com[0] + shift[0], com[1] + shift[1]]
        try:
            projected = support_point(points, desired, margin)
        except ValueError:
            return False
        return math.hypot(projected[0] - desired[0], projected[1] - desired[1]) <= 1e-4

    def _durations(self):
        spec = self.morph["transition"]
        return {
            "LOWERING": float(spec["lowering_s"]),
            "FOLDING": float(spec["folding_s"]),
            "UNFOLDING": float(spec["unfolding_s"]),
            "JACKING_UP": float(spec["jacking_s"]),
            "SETTLING": float(spec["settling_s"]),
            "CRAWL_ENTER": float(spec["crawl_s"]),
            "CRAWL_EXIT": float(spec["crawl_s"]),
            "SENTRY_ENTER": float(spec["sentry_s"]),
            "SENTRY_EXIT": float(spec["sentry_s"]),
            "WAVE_SHIFT": float(spec["wave_shift_s"]),
            "WAVE_LIFT": float(spec["wave_lift_s"]),
            "WAVE_SWING": float(spec["wave_swing_s"]),
            "WAVE_PLANT": float(spec["wave_plant_s"]),
        }

    def _direct(self, source, target):
        table = {
            ("HEXAPOD_WALK", "WHEEL_ROVER"): ["LOWERING", "FOLDING"],
            ("HEXAPOD_WALK", "STEALTH_CRAWL"): ["CRAWL_ENTER"],
            ("HEXAPOD_WALK", "SENTRY_GIMBAL"): ["SENTRY_ENTER"],
            ("HEXAPOD_WALK", "WAVE_GREET"): ["WAVE_SHIFT", "WAVE_LIFT", "WAVE_SWING", "WAVE_PLANT"],
            ("WHEEL_ROVER", "HEXAPOD_WALK"): ["UNFOLDING", "JACKING_UP", "SETTLING"],
            ("STEALTH_CRAWL", "HEXAPOD_WALK"): ["CRAWL_EXIT"],
            ("SENTRY_GIMBAL", "HEXAPOD_WALK"): ["SENTRY_EXIT"],
        }
        return list(table.get((source, target), []))

    def _route(self, target):
        direct = self._direct(self.mode, target)
        if direct or (self.mode, target) in {
            ("HEXAPOD_WALK", "WHEEL_ROVER"), ("HEXAPOD_WALK", "STEALTH_CRAWL"),
            ("HEXAPOD_WALK", "SENTRY_GIMBAL"), ("HEXAPOD_WALK", "WAVE_GREET"),
            ("WHEEL_ROVER", "HEXAPOD_WALK"), ("STEALTH_CRAWL", "HEXAPOD_WALK"),
            ("SENTRY_GIMBAL", "HEXAPOD_WALK"),
        }:
            return direct
        if self.mode == "WAVE_GREET":
            return self._direct("HEXAPOD_WALK", target)
        return self._direct(self.mode, "HEXAPOD_WALK") + ["MARK_HEX"] + self._direct("HEXAPOD_WALK", target)

    def _set_mode(self, mode):
        self.mode = mode
        if not self.trace or self.trace[-1] != mode:
            self.trace.append(mode)

    def _capture(self, sensors):
        self._origin_height = self.cfg["stance_height"] if self.height_override is None else self.height_override
        self._origin_mast = self.mast_target
        self._origin_rpy = tuple(self._gimbal_rpy)
        measured = sensors.get("q")
        if self.joint_override:
            self._origin_joints = {leg: values[:] for leg, values in self.joint_override.items()}
        elif measured:
            self._origin_joints = {leg: list(measured[leg]) for leg in LEGS}
        else:
            self._origin_joints = {leg: values[:] for leg, values in self.unfold_targets.items()}
        self._origin_fr = self._origin_joints["FR"][:]

    def _start_next(self, sensors):
        durations = self._durations()
        while self.chain:
            name = self.chain.pop(0)
            if name == "MARK_HEX":
                self._set_mode("HEXAPOD_WALK")
                self.gait_edge = "tripod"
                continue
            self.phase = name
            self.phase_t = 0.0
            self.phase_duration = durations[name]
            self._capture(sensors)
            if name == "SENTRY_ENTER":
                self.scan_t = 0.0
                self._manual_hold = 0.0
                self._manual_rpy = [0.0, 0.0, 0.0]
                self._lock_rpy = [self._gimbal_rpy[1], self._gimbal_rpy[2]]
            if name.startswith("WAVE_"):
                self._set_mode("WAVE_GREET")
            if name == "CRAWL_ENTER":
                self.gait_edge = str(self.morph.get("crawl_gait", "tripod"))
            return
        final = self.pending or self.mode
        self._set_mode(final)
        self.phase = "IDLE"
        self.busy = False
        self.pending = None
        if final == "HEXAPOD_WALK":
            self.gait_edge = "tripod"
        elif final == "STEALTH_CRAWL":
            self.gait_edge = str(self.morph.get("crawl_gait", "tripod"))

    def _update_sentry(self, dt, vx, vy, wz, beacon):
        spec = self.morph["sentry"]
        roll_lim = float(spec["roll_amp"])
        pitch_lim = float(spec["pitch_amp"])
        yaw_lim = float(spec["yaw_amp"])
        manual = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
        if manual:
            u_pitch = -_clamp(float(vx) / 0.18, 1.0)
            u_yaw = _clamp(float(wz) / 1.05, 1.0)
            u_roll = -_clamp(float(vy) / 0.10, 1.0)
            self._manual_rpy[0] = _clamp(self._manual_rpy[0] + u_roll * 1.30 * dt, roll_lim)
            self._manual_rpy[1] = _clamp(self._manual_rpy[1] + u_pitch * 1.50 * dt, pitch_lim)
            self._manual_rpy[2] = _clamp(self._manual_rpy[2] + u_yaw * 1.85 * dt, yaw_lim)
            self._manual_hold = 8.0
            self._lock_rpy = [self._manual_rpy[1], self._manual_rpy[2]]
            self.sentry_state = "MANUAL"
            desired = tuple(self._manual_rpy)
        elif self._manual_hold > 0.0:
            self._manual_hold = max(0.0, self._manual_hold - dt)
            self._lock_rpy = [self._manual_rpy[1], self._manual_rpy[2]]
            self.sentry_state = "MANUAL"
            desired = tuple(self._manual_rpy)
        elif beacon and beacon.get("detected"):
            cx = float(beacon.get("cx_norm", 0.0))
            cy = float(beacon.get("cy_norm", 0.0))
            if abs(cy) > 0.015:
                self._lock_rpy[0] = _clamp(self._lock_rpy[0] + 1.85 * cy * dt, pitch_lim)
            if abs(cx) > 0.015:
                self._lock_rpy[1] = _clamp(self._lock_rpy[1] - 2.25 * cx * dt, yaw_lim)
            self._manual_rpy = [0.0, self._lock_rpy[0], self._lock_rpy[1]]
            self.sentry_state = "LOCKED"
            desired = (0.0, self._lock_rpy[0], self._lock_rpy[1])
        else:
            self.scan_t += dt
            desired = self.sentry_rpy(self.scan_t, None)
            self._lock_rpy = [desired[1], desired[2]]
            self._manual_rpy = list(desired)
            self.sentry_state = "SCANNING"
        # Elliptical cone bound keeps simultaneous pitch+yaw+roll inside 6-foot friction/support limits.
        norm = math.sqrt(
            (desired[0] / max(1e-4, roll_lim)) ** 2
            + (desired[1] / max(1e-4, pitch_lim)) ** 2
            + (desired[2] / max(1e-4, yaw_lim)) ** 2
        )
        if norm > 1.0:
            desired = (desired[0] / norm, desired[1] / norm, desired[2] / norm)
        slew = 2.60 * dt
        for i in range(3):
            diff = desired[i] - self._gimbal_rpy[i]
            self._gimbal_rpy[i] += _clamp(diff, slew)
        self.rpy_offset = tuple(self._gimbal_rpy)

    def update(self, dt, vx=0.0, wz=0.0, sensors=None, vy=0.0):
        sensors = sensors or {}
        dt = float(dt)
        vx, vy, wz = float(vx), float(vy), float(wz)
        self.reanchor_pending = False
        self.gait_edge = None
        self._apply(sensors)
        if self.busy:
            self.phase_t += dt
            if self.phase_t >= self.phase_duration - 1e-9:
                finished = self.phase
                self._start_next(sensors)
                if finished in ("SETTLING", "SENTRY_EXIT"):
                    self.reanchor_pending = True
                self._apply(sensors)
        self._command_wheels(dt, vx, wz)
        if self.mode == "SENTRY_GIMBAL" and self.phase == "IDLE":
            self._update_sentry(dt, vx, vy, wz, sensors.get("beacon"))
        elif self.phase not in ("SENTRY_ENTER", "SENTRY_EXIT"):
            self.sentry_state = "IDLE"
            self._gimbal_rpy = [0.0, 0.0, 0.0]
        return self

    def _blend(self, start, end, u):
        scale = quintic(u)
        blended = {}
        for leg in LEGS:
            blended[leg] = [start[leg][i] + (end[leg][i] - start[leg][i]) * scale for i in range(3)]
        return blended

    def _progress(self):
        if self.phase_duration <= 0.0:
            return 1.0
        return max(0.0, min(1.0, self.phase_t / self.phase_duration))

    def _apply(self, sensors):
        u = self._progress()
        stance = self.cfg["stance_height"]
        wheel_h = self.wheel_height()
        crawl_h = float(self.morph["crawl_stance_height"])
        mast_up = float(self.morph.get("mast_up_rad", 0.0))
        mast_fold = float(self.morph["mast_fold_rad"])
        self.joint_override = None
        self.fr_override = None
        self.rpy_offset = (0.0, 0.0, 0.0)
        self.xy_offset = (0.0, 0.0)
        self.freeze_velocity = False
        self.speed_cap = None
        self.height_override = None
        phase = self.phase
        if phase == "LOWERING":
            self.height_override = self._origin_height + (wheel_h - self._origin_height) * quintic(u)
            self.mast_target = self._origin_mast + (mast_fold - self._origin_mast) * quintic(u)
            self.freeze_velocity = True
        elif phase == "FOLDING":
            self.height_override = wheel_h
            self.mast_target = mast_fold
            self.joint_override = self._blend(self._origin_joints, self.fold_targets, u)
            self.freeze_velocity = True
        elif phase == "UNFOLDING":
            self.height_override = wheel_h
            self.mast_target = mast_fold
            self.joint_override = self._blend(self._origin_joints, self.unfold_targets, u)
            self.freeze_velocity = True
        elif phase == "JACKING_UP":
            self.height_override = self._origin_height + (stance - self._origin_height) * quintic(u)
            self.mast_target = self._origin_mast + (mast_up - self._origin_mast) * quintic(u)
            self.freeze_velocity = True
        elif phase == "SETTLING":
            self.height_override = None
            self.mast_target = mast_up
            self.freeze_velocity = True
        elif phase == "CRAWL_ENTER":
            self.height_override = self._origin_height + (crawl_h - self._origin_height) * quintic(u)
            self.mast_target = self._origin_mast + (mast_fold - self._origin_mast) * quintic(u)
            self.freeze_velocity = True
            self.speed_cap = float(self.morph["crawl_speed_cap"])
            if self.phase_t <= 1e-12:
                self.gait_edge = str(self.morph.get("crawl_gait", "tripod"))
        elif phase == "CRAWL_EXIT":
            self.height_override = self._origin_height + (stance - self._origin_height) * quintic(u)
            self.mast_target = self._origin_mast + (mast_up - self._origin_mast) * quintic(u)
            self.freeze_velocity = True
        elif phase == "SENTRY_ENTER":
            self.mast_target = mast_up
            self.freeze_velocity = True
            self.sentry_state = "ENTERING"
            self.rpy_offset = tuple(self._gimbal_rpy)
        elif phase == "SENTRY_EXIT":
            self.mast_target = mast_up
            self.freeze_velocity = True
            self.sentry_state = "EXITING"
            scale = 1.0 - quintic(u)
            self._gimbal_rpy = [self._origin_rpy[i] * scale for i in range(3)]
            self.rpy_offset = tuple(self._gimbal_rpy)
        elif phase == "WAVE_SHIFT":
            self.freeze_velocity = True
            self.xy_offset = tuple(value * quintic(u) for value in self.morph["wave"]["com_shift"])
            self.mast_target = mast_up
        elif phase == "WAVE_LIFT":
            self.freeze_velocity = True
            self.xy_offset = tuple(self.morph["wave"]["com_shift"])
            self.fr_override = self._wave_arm(u, 0.0)
            self.mast_target = mast_up
        elif phase == "WAVE_SWING":
            self.freeze_velocity = True
            self.xy_offset = tuple(self.morph["wave"]["com_shift"])
            self.fr_override = self._wave_arm(1.0, u)
            self.mast_target = mast_up
        elif phase == "WAVE_PLANT":
            self.freeze_velocity = True
            self.xy_offset = tuple(value * (1.0 - quintic(u)) for value in self.morph["wave"]["com_shift"])
            self.fr_override = self._wave_arm(1.0 - u, 0.0)
            self.mast_target = mast_up
        elif self.mode == "WHEEL_ROVER":
            self.height_override = wheel_h
            self.mast_target = mast_fold
            self.joint_override = {leg: values[:] for leg, values in self.fold_targets.items()}
            self.freeze_velocity = True
        elif self.mode == "STEALTH_CRAWL":
            self.height_override = crawl_h
            self.mast_target = mast_fold
            self.speed_cap = float(self.morph["crawl_speed_cap"])
        elif self.mode == "SENTRY_GIMBAL":
            self.mast_target = mast_up
            self.freeze_velocity = True
            self.rpy_offset = tuple(self._gimbal_rpy)
        elif self.mode == "WAVE_GREET":
            self.freeze_velocity = True
            self.mast_target = mast_up
        else:
            self.mast_target = mast_up

    def _wave_arm(self, lift, swing):
        spec = self.morph["wave"]
        base = self._origin_fr or self.unfold_targets["FR"]
        raised = [0.0, float(spec["lift_pitch"]), float(spec["lift_knee"])]
        scale = max(0.0, min(1.0, lift))
        pose = [base[i] + (raised[i] - base[i]) * scale for i in range(3)]
        pose[0] += float(spec["swing_yaw"]) * math.sin(4.0 * math.pi * max(0.0, min(1.0, swing)))
        limited = []
        for angle, (low, high) in zip(pose, self.cfg["joint_limits_deg"]):
            limited.append(min(math.radians(high), max(math.radians(low), angle)))
        return limited

    def _command_wheels(self, dt, vx, wz):
        driving = self.mode == "WHEEL_ROVER" and self.phase == "IDLE" and not self.busy
        left, right = self.differential(vx, wz) if driving else (0.0, 0.0)
        target = {"FL": left, "RL": left, "FR": right, "RR": right}
        accel = float(self.wheel_accel_override if self.wheel_accel_override is not None
                      else self.morph["wheel_accel"]) * dt
        for name in WHEELS:
            delta = target[name] - self._wheel_now[name]
            if delta > accel:
                delta = accel
            elif delta < -accel:
                delta = -accel
            self._wheel_now[name] += delta
            self.wheel_omega[name] = self._wheel_now[name]
