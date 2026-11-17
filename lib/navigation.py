"""Reactive range-based reconnaissance, without ground-truth position input."""
import math
from terrain_navigation import TerrainNavigator

SENSORS=("front","front_left","front_right","left","right")


class Navigator:
    def __init__(self,cfg):
        self.cfg=cfg
        self.state="cruise"
        self.turn_direction=1.
        self.elapsed=0.
        self.turns=0
        self.transitions=[]
        self.turn_start=None
        self.clear_time=0.
        self.terrain_policy=TerrainNavigator(cfg)

    def update(self,dt,ranges,state=None,loco=None):
        if not all(k in ranges and math.isfinite(ranges[k]) and ranges[k]>=0 for k in SENSORS):
            self.state="sensor_fault"
            return [0.,0.,0.]
        if state and loco and loco.terrain:
            command=self.terrain_policy.update(dt,ranges,state,loco)
            self.state,self.turns=self.terrain_policy.state,self.terrain_policy.turns
            return command
        self.elapsed+=dt
        clearance=min(ranges[k] for k in ("front","front_left","front_right"))
        terrain_blocked=bool(loco and (loco.blocked or loco.recovery.state=='SAFE_STOP'))
        if self.state=='sensor_fault':
            self.state='brake'
            self.elapsed=0.
        if self.state=="cruise" and (clearance<self.cfg["obstacle_stop_distance"] or terrain_blocked):
            self.state="brake"
            self.elapsed=0.
            self.turn_direction=1. if ranges["front_left"]+ranges["left"]>=ranges["front_right"]+ranges["right"] else -1.
            self.transitions.append("brake")
        stopped=(math.hypot(*state.velocity[:2])<.003 and not loco.swings and state.confident) if state and loco else self.elapsed>=1.5
        if self.state=="brake" and stopped:
            if terrain_blocked:
                self.state='blocked'
                return [0.,0.,0.]
            self.state="turn"
            self.elapsed=0.
            self.turn_start=state.rpy[2] if state else None
            self.turns+=1
            self.transitions.append("turn")
        if self.state=="turn":
            self.clear_time=self.clear_time+dt if clearance>self.cfg['obstacle_release_distance'] else 0.
            turned=abs(math.atan2(math.sin(state.rpy[2]-self.turn_start),math.cos(state.rpy[2]-self.turn_start)))>.08 if state and self.turn_start is not None else self.elapsed>=3.
            if turned and self.clear_time>.25:
                self.state="cruise"
                self.elapsed=0.
                self.transitions.append("cruise")
            elif self.elapsed>=30.:
                self.state="blocked"
                self.transitions.append("blocked")
        if self.state=="cruise":
            # Map-constrained motion is enforced by the same foothold planner
            # for autonomous and manual movement. No blind lateral escape.
            return [.8,0.,0.]
        if self.state=="turn":return [0.,self.turn_direction,0.]
        return [0.,0.,0.]
