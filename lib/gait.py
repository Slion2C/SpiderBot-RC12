"""Quasi-static crawl planner. Virtual coordinates never move physical nodes."""
import math
from kinematics import (LEGS, TRIPODS, neutral, rotate, support_point, smooth,
                        interpolate, body_to_leg, inverse)


class Crawl:
    def __init__(self, cfg):
        self.cfg = cfg
        self.center = [0., 0.]
        self.nominal = [0., 0.]
        self.yaw = 0.
        self.feet = {leg: neutral(leg, cfg) for leg in LEGS}
        self.index = 0
        self.phase = "stand"
        self.elapsed = 0.
        self.slot = cfg["cycle_seconds"] / 2
        self.active = False
        self.swing_legs = ()

    def begin(self, command):
        self.swing_legs = TRIPODS[self.index]
        v = command[0] * self.cfg["step_length"] / self.cfg["cycle_seconds"]
        omega = command[1] * self.cfg["turn_speed"]
        lateral = (command[2] if len(command)>2 else 0)*self.cfg["step_length"]/self.cfg["cycle_seconds"]
        vx, vy = rotate(v, lateral, self.yaw)
        self.nominal[0] += vx * self.slot
        self.nominal[1] += vy * self.slot
        self.start_center = self.center[:]
        self.start_yaw = self.yaw
        self.target_yaw = self.yaw + omega * self.slot
        support = [self.feet[k][:2] for k in LEGS if k not in self.swing_legs]
        self.target_center = support_point(support, self.nominal, self.cfg["support_margin"])
        self.starts = {leg:self.feet[leg][:] for leg in self.swing_legs}
        self.targets = {}
        for leg in self.swing_legs:
            n = neutral(leg, self.cfg)
            x,y = rotate(n[0],n[1],self.target_yaw+omega*self.slot*.5)
            self.targets[leg] = [self.nominal[0]+x+vx*self.slot*.5,
                                 self.nominal[1]+y+vy*self.slot*.5,n[2]]
        self.elapsed = 0.
        self.active = True

    def update(self, dt, command):
        if not self.active and any(abs(v) > 1e-8 for v in command):
            self.begin(command)
        if self.active:
            self.elapsed += dt
            t = min(self.elapsed / self.slot, 1.)
            if t < 0.36:
                self.phase = "shift"
                u = smooth(t / .36)
                self.center = interpolate(self.start_center, self.target_center, u)
                self.yaw = self.start_yaw + (self.target_yaw - self.start_yaw) * u
            elif t < 0.88:
                self.phase = "swing"
                self.center = self.target_center[:]
                self.yaw = self.target_yaw
                u = (t - .36) / .52
                for leg in self.swing_legs:
                    self.feet[leg] = interpolate(self.starts[leg], self.targets[leg], smooth(u))
                    self.feet[leg][2] += self.cfg["step_height"] * math.sin(math.pi * u) ** 2
            else:
                self.phase = "settle"
                for leg in self.swing_legs:
                    self.feet[leg] = self.targets[leg][:]
            if t >= 1:
                self.active = False
                self.index = 1-self.index
        else:
            self.phase = "stand"
            self.swing_legs = ()
        targets = {}
        for leg, p in self.feet.items():
            x, y = rotate(p[0] - self.center[0], p[1] - self.center[1], -self.yaw)
            targets[leg] = inverse(body_to_leg([x, y, p[2]], leg, self.cfg), self.cfg)
        return targets
