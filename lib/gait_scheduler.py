"""Phase oscillator with contact-gated liftoff and stance-preserving switches."""
from kinematics import LEGS,ORDER,TRIPODS


SPECS={'tripod':(1.8,.60,TRIPODS),
       'ripple':(4.8,2/3,(('FL','RR'),('ML','FR'),('RL','MR'))),
       'wave':(18.0,5/6,tuple((k,) for k in ORDER))}


class GaitScheduler:
    def __init__(self,mode,periods=None,duties=None):
        self.period_scale=1.
        self.mode=mode
        self.requested=mode
        self.clock=0.
        self.index=0
        self.due=0.
        self.switches=0
        self.liftoffs=0
        self.periods=dict(periods or {})
        self.duties=dict(duties or {})
        if any(name not in SPECS or not SPECS[name][1]<=float(v)<1 for name,v in self.duties.items()):
            raise ValueError('Unsafe gait duty factor')
        if any(name not in SPECS or not 0.25<=float(value)<=60 for name,value in self.periods.items()):
            raise ValueError('Invalid gait period')

    @property
    def period(self):return self.periods.get(self.mode,SPECS[self.mode][0])*self.period_scale
    @property
    def beta(self):return self.duties.get(self.mode,SPECS[self.mode][1])

    def scale_period(self,value):
        value=max(.4,min(1.,value))
        self.due=self.clock+max(0.,self.due-self.clock)*value/self.period_scale
        self.period_scale=value

    def request(self,mode):
        if mode in SPECS:self.requested=mode

    def stance_horizons(self):
        groups=SPECS[self.mode][2]
        wait=max(0.,self.due-self.clock)
        return {leg:wait+((i-self.index)%len(groups))*self.period/len(groups)
                for i,group in enumerate(groups) for leg in group}

    def update(self,dt,moving,swings,allowed):
        self.clock+=dt
        if self.requested!=self.mode and not swings:
            self.mode=self.requested
            self.index=0
            self.due=self.clock+.15
            self.switches+=1
        if not moving or self.clock<self.due:return ()
        if self.mode=='wave' and swings:return ()
        groups=SPECS[self.mode][2]
        group=groups[self.index%len(groups)]
        if any(k in swings for k in group) or not allowed(group):return ()
        self.index=(self.index+1)%len(groups)
        self.due=self.clock+self.period/len(groups)
        self.liftoffs+=len(group)
        return group
