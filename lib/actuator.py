"""Mutually exclusive position actuation with bounded targets and slew."""
import math
from kinematics import JOINTS


class Actuator:
    def __init__(self,cfg,motors,ankles):
        self.cfg,self.motors,self.ankles=cfg,motors,ankles
        self.previous=None
        self.slew_limited=0

    def send(self,dt,targets,ankle_targets):
        # Validate the complete transaction before sending any motor command.
        if dt<=0 or set(targets)!=set(self.ankles) or set(ankle_targets)!=set(self.ankles):
            raise ValueError('incomplete_target_batch')
        for leg,q in targets.items():
            if len(q)!=3:raise ValueError('joint_target_shape')
            for angle,(low,high) in zip(q,self.cfg['joint_limits_deg']):
                if not math.isfinite(angle):raise ValueError('nonfinite_target')
                if not math.radians(low)<=angle<=math.radians(high):raise ValueError('joint_target_limit')
            if not math.isfinite(ankle_targets[leg]) or not -2.9<=ankle_targets[leg]<=1.3:
                raise ValueError('ankle_target_limit')
        applied={}
        for leg,q in targets.items():
            applied[leg]=[]
            for i,(joint,angle) in enumerate(zip(JOINTS,q)):
                if self.previous:
                    previous=self.previous[leg][i]
                    change=max(-self.cfg['max_velocity']*dt,min(self.cfg['max_velocity']*dt,angle-previous))
                    self.slew_limited+=abs(change-(angle-previous))>1e-8
                    angle=previous+change
                applied[leg].append(angle)
                self.motors[f'{leg}_{joint}'].setPosition(angle)
            # Preserve sole orientation when the main pitch joints are slewed.
            ankle=ankle_targets[leg]+sum(q[1:])-sum(applied[leg][1:])
            self.ankles[leg].setPosition(max(-2.9,min(1.3,ankle)))
        self.previous=applied
        return applied
