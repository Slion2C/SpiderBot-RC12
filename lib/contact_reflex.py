"""Bounded recovery and independent per-leg swing/reflex trajectories."""
import math


def quintic(t):
    t=max(0.,min(1.,t))
    return t*t*t*(10+t*(-15+6*t))


class Swing:
    def __init__(self,start,target,duration,lift,normal):
        self.start=start[:]
        self.target=target[:]
        self.duration=duration
        self.lift=lift
        self.normal=normal
        self.elapsed=0.
        self.probe=0.
        self.retries=0
        self.cleared=False
        self.done=False
        self.failed=False
        self.reflex='swing'
        self.failure=''
        self.wall_time=0.
        self.clock_rate=1.
        self.stop_rate=1.

    def request_stop(self):
        # Retain the current curve and phase. Ramp its clock rather than
        # restarting the lift or jumping to a later point of the trajectory.
        self.stop_rate=max(1.,(self.duration-self.elapsed)/1.25)

    def update(self,dt,contact,actual,wall=False,safe_landing=False):
        if self.done or self.failed:return self.target[:]
        self.clock_rate+=min(max(0.,self.stop_rate-self.clock_rate),dt*max(1.,self.stop_rate-1.)/.10)
        self.elapsed+=dt*self.clock_rate
        u=min(1.,self.elapsed/self.duration)
        if not contact:self.cleared=True
        self.wall_time=self.wall_time+dt if wall else 0.
        # A bumper pulse is not evidence of a lateral obstacle. Only a
        # localized tibia collision may request an elevator retry.
        near=math.hypot(actual[0]-self.target[0],actual[1]-self.target[1])<.008
        landing=(near and abs(actual[2]-self.target[2])<.015) or safe_landing
        lateral_collision=contact and self.cleared and u>.72 and not landing
        confirmed_wall=wall and self.cleared and u>.2 and self.wall_time>=.024
        if (confirmed_wall or lateral_collision) and self.retries<2:
            self.start=actual[:]
            self.elapsed=0.
            self.duration=max(2.5,self.duration)
            self.lift+=.012
            self.retries+=1
            self.cleared=False
            self.wall_time=0.
            self.reflex='elevator'
            u=0.
        if contact and self.cleared and u>.72 and landing:
            self.target=actual[:]
            self.done=True
            self.reflex='early_touch'
            return self.target[:]
        staged=self.lift>.02 or abs(self.target[2]-self.start[2])>.012
        v=quintic((u-.2)/.6) if staged else quintic(u)
        p=[self.start[i]+(self.target[i]-self.start[i])*v for i in range(3)]
        peak=max(self.start[2],self.target[2])+self.lift
        if staged:
            p[2]=(self.start[2]+(peak-self.start[2])*quintic(u/.35) if u<.35 else
                  peak if u<.65 else peak+(self.target[2]-peak)*quintic((u-.65)/.35))
        else:
            p[2]=(self.start[2]+(peak-self.start[2])*quintic(u/.5) if u<.5 else
                  peak+(self.target[2]-peak)*quintic((u-.5)/.5))
        if u>=1:
            if contact and landing:
                self.target=actual[:]
                self.done=True
            elif contact:
                self.target=actual[:]
                self.failed=True
                self.failure='landing_collision'
                return self.target[:]
            else:
                # Search depth is bounded to 6 mm. The old 20 mm search drove a foot
                # 18.6 mm under the floor in auto_nav when its contact never reported.
                self.probe+=.020*dt
                p=self.target[:]
                p[2]-=self.probe
                self.reflex='probe'
                if self.probe>=.006:
                    self.probe=.006
                    p[2]=self.target[2]-.006
                    self.target=p[:]
                    self.failed=True
                    self.failure='touchdown_not_found'
        return p


class Recovery:
    def __init__(self):
        self.state='WALK'
        self.elapsed=0.
        self.attempts=0
        self.reason=''
        self.healthy=0.

    def hold(self,reason):
        if self.state=='WALK':
            self.state='HOLD'
            self.elapsed=0.
            self.reason=reason

    def update(self,dt,supported,can_replan):
        if self.state=='SAFE_STOP':return
        if self.state=='WALK':
            self.healthy=self.healthy+dt if supported else 0.
            if self.healthy>10:self.attempts=0
            return
        self.elapsed+=dt
        self.healthy=0.
        if self.elapsed>5 or self.attempts>=2:
            self.state='SAFE_STOP'
            return
        if self.state=='HOLD' and self.elapsed>.15:self.state='PROBE'
        if supported and can_replan and self.elapsed>.4:
            self.state='REPLAN'
            self.attempts+=1
            self.state='WALK'
            self.elapsed=0.
            self.reason=''
