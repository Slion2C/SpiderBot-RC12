"""8 ms cycle monitor, link watchdog, battery/thermal model, and fault injection.

No Webots types. The controller feeds measured torques and wheel/joint rates.
"""
from collections import deque


class EmbeddedRuntime:
    def __init__(self, morph):
        self.nominal = float(morph.get("nominal_period_s", 0.008))
        self.samples = deque(maxlen=250)
        self.overrun_count = 0
        self.timeout = float(morph.get("watchdog_timeout_s", 0.5))
        self.external = False
        self.last_feed = None
        battery = morph["battery"]
        self.v_full = float(battery["v_full"])
        self.v_empty = float(battery["v_empty"])
        v_nom = 0.5 * (self.v_full + self.v_empty)
        self.capacity_j = (float(battery["capacity_mah"]) / 1000.0) * v_nom * 3600.0
        self.energy_j = self.capacity_j
        self.base_w = float(morph.get("mcu_base_power_w", 2.5))
        self.efficiency = float(morph.get("motor_efficiency", 0.72))
        thermal = morph["thermal"]
        self.alpha = float(thermal["alpha"])
        self.beta = float(thermal["beta"])
        self.ambient = float(thermal["ambient_c"])
        self.warn_c = float(thermal["warn_c"])
        self.limit_c = float(thermal["limit_c"])
        self.temps = {}
        self.faults = {}
        self.power_w = self.base_w
        self.voltage = self.v_full
        self.soc = 1.0
        self.temp_alarm = False
        self.temp_limit = False
        self.speed_scale = 1.0

    def note_cycle(self, elapsed_s):
        elapsed = max(0.0, float(elapsed_s))
        self.samples.append(elapsed)
        if elapsed > self.nominal * 1.25:
            self.overrun_count += 1

    def timing(self):
        if not self.samples:
            return {"avg_ms": 0.0, "max_ms": 0.0, "jitter_ms": 0.0, "overrun_count": self.overrun_count}
        average = sum(self.samples) / len(self.samples)
        peak = max(self.samples)
        jitter = max(abs(sample - self.nominal) for sample in self.samples)
        return {
            "avg_ms": average * 1000.0,
            "max_ms": peak * 1000.0,
            "jitter_ms": jitter * 1000.0,
            "overrun_count": self.overrun_count,
        }

    def feed(self, now):
        self.external = True
        self.last_feed = float(now)

    def watchdog_expired(self, now):
        if not self.external or self.last_feed is None:
            return False
        return float(now) - self.last_feed > self.timeout

    def update_power(self, dt, pairs):
        mechanical = sum(abs(float(torque) * float(speed)) for torque, speed in pairs)
        self.power_w = self.base_w + mechanical / self.efficiency
        self.energy_j = max(0.0, self.energy_j - self.power_w * float(dt))
        self.soc = self.energy_j / self.capacity_j if self.capacity_j else 0.0
        if self.faults.get("low_battery"):
            self.soc = min(self.soc, 0.05)
            self.energy_j = self.soc * self.capacity_j
        self.voltage = self.v_empty + (self.v_full - self.v_empty) * self.soc
        self.speed_scale = 0.25 if self.soc < 0.08 or self.faults.get("low_battery") else 1.0
        if self.temp_limit:
            self.speed_scale = min(self.speed_scale, 0.4)
        elif self.temp_alarm:
            self.speed_scale = min(self.speed_scale, 0.7)
        return self.power_w

    def update_thermal(self, dt, torques):
        alarm = False
        limited = False
        step = float(dt)
        for name, torque in torques.items():
            temperature = self.temps.get(name, self.ambient)
            temperature += step * (self.alpha * float(torque) ** 2 - self.beta * (temperature - self.ambient))
            self.temps[name] = temperature
            if temperature >= self.warn_c:
                alarm = True
            if temperature >= self.limit_c:
                limited = True
        self.temp_alarm = alarm
        self.temp_limit = limited
        return max(self.temps.values(), default=self.ambient)

    def inject(self, name, enable=True):
        if name == "clear":
            self.faults.clear()
            return
        if name not in ("foot_sensor_dropout", "depth_blackout", "low_battery"):
            raise ValueError(name)
        if enable:
            self.faults[name] = True
        else:
            self.faults.pop(name, None)

    def active(self, name=None):
        if name is None:
            return dict(self.faults)
        return bool(self.faults.get(name))

    def snapshot(self):
        timing = self.timing()
        return {
            "soc": self.soc,
            "voltage": self.voltage,
            "power_w": self.power_w,
            "temp_c": max(self.temps.values(), default=self.ambient),
            "temp_alarm": self.temp_alarm,
            "speed_scale": self.speed_scale,
            "watchdog": self.external and self.last_feed is not None,
            "faults": sorted(self.faults),
            "timing": timing,
        }
