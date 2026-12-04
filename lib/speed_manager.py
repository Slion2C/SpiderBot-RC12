"""Physical velocity commands and cycle-based governor; no truth input."""
from dataclasses import dataclass
import math

@dataclass(frozen=True)
class MotionCommand:
    vx: float = 0.
    vy: float = 0.
    wz: float = 0.
    target_height: float | None = None
    gait_hint: str | None = None
    stop_requested: bool = False

    def __post_init__(self):
        if not all(math.isfinite(v) for v in (self.vx,self.vy,self.wz)):
            raise ValueError('nonfinite_velocity')
        if self.target_height is not None and not math.isfinite(self.target_height):
            raise ValueError('nonfinite_height')
        if self.gait_hint not in (None,'tripod','ripple','wave'):
            raise ValueError('unknown_gait')

    @classmethod
    def from_legacy(cls,command,speed,lateral,turn):
        return cls(command[0]*speed,(command[2] if len(command)>2 else 0.)*lateral,command[1]*turn)

class SpeedManager:
    def __init__(self,cfg):
        self.cfg=cfg
        self.stride_scale=1.
        self.cycles_failed=0
        self.window=self.target_integral=self.actual_integral=self.warmup=0.
        self.mode=''
        self.status={}
        self.should_safe_stop=False
        self.direction=None
        self.eligible_prev=False

    def update(self,dt,command,velocity,rpy,period,mode,eligible=True,collision=False,stop_contact=False):
        requested=math.hypot(command.vx,command.vy)
        direction=(command.vx/requested,command.vy/requested) if requested>.001 else None
        changed=(direction is not None and self.direction is not None and
                 sum(a*b for a,b in zip(direction,self.direction))<.5)
        measured=[math.cos(rpy[2])*velocity[0]+math.sin(rpy[2])*velocity[1],
                  -math.sin(rpy[2])*velocity[0]+math.cos(rpy[2])*velocity[1]]
        # Signed progress rejects sideways slip and backwards motion.
        actual=(measured[0]*command.vx+measured[1]*command.vy)/requested if requested>1e-5 else 0.
        reason=''
        if requested<.001 or self.mode!=mode or changed:
            self.window=self.target_integral=self.actual_integral=self.warmup=0.
            self.cycles_failed=0
            self.stride_scale=1.
            self.mode=mode
        self.direction=direction
        # Leaving a wait/protection state restarts the grace ramp: the body is
        # still accelerating from ~0 and must not be scored against full speed yet.
        resuming=eligible and not self.eligible_prev
        self.eligible_prev=eligible
        if resuming:
            self.warmup=self.window=self.target_integral=self.actual_integral=0.
        if requested>=.001 and not changed and eligible and not collision and not stop_contact:
            self.warmup+=dt
            if self.warmup>=max(2.,period):
                self.window+=dt
                self.target_integral+=requested*dt
                self.actual_integral+=max(0.,actual)*dt
                if self.window>=period:
                    if self.actual_integral<self.cfg.get('speed_feedback_ratio',.8)*self.target_integral:
                        self.cycles_failed+=1
                        self.stride_scale=max(.7,self.stride_scale*.9)
                    else:
                        self.cycles_failed=0
                        self.stride_scale=min(1.,self.stride_scale+.025)
                    self.window=self.target_integral=self.actual_integral=0.
        if self.cycles_failed:reason='speed_tracking_replan'
        if not eligible:reason='support_or_recovery'
        scale=1.  # Strides shorten via the gait clock, not by sacrificing body speed.
        if collision or stop_contact:
            scale=min(scale,.5)
            reason='collision' if collision else 'suspension_stop'
        self.should_safe_stop=(not self.cfg.get('disable_speed_safe_stop',False)) and self.cycles_failed>=2
        if self.should_safe_stop:scale=0.;reason='speed_tracking_two_cycles'
        self.status=dict(target_velocity_m_s=[command.vx,command.vy,command.wz],
            target_speed_m_s=requested,estimated_speed_m_s=actual,scale=scale,
            failed_cycles=self.cycles_failed,stride_scale=self.stride_scale,reason=reason)
        return scale
