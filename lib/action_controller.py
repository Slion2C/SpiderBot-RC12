"""Contact-gated pose actions and bounded terrain missions, without truth input."""
import math
from motion_types import ActionCommand
from contact_reflex import quintic

class ActionController:
    DURATIONS={'crouch':(.55,.30,.55),'stand':(.55,0.,.55),
               'body_hop':(.45,.12,.75),'airborne_jump_experimental':(.65,.12,.18)}
    MISSIONS={'step_up','step_down','gap_cross','recovery'}
    def __init__(self,cfg=None):
        self.cfg=cfg or {}
        self.name='';self.elapsed=0.;self.active=False;self.completed=False
        self.offset=0.;self.phase='idle';self.vertical_rate=.012
        self.failure='';self.result='';self.origin=None;self.ground_origin=None;self.flight=0.;self.max_flight=0.
        self.landing_elapsed=0.;self.healthy=0.;self.hold_time=0.

    def request(self,name,state=None,terrain=False):
        name='body_hop' if name=='hop' else str(name.value if isinstance(name,ActionCommand) else name)
        if name not in self.DURATIONS and name not in self.MISSIONS:raise ValueError('unknown_action')
        if self.active:return False
        if state is not None:
            if max(abs(v) for v in state.rpy[:2])>math.radians(5):return False
            if sum(state.contacts.values())<4 or not state.confident:return False
        if name in self.MISSIONS-{'recovery'} and not terrain:return False
        self.start_offset=self.offset
        self.name=name;self.elapsed=0.;self.active=True;self.completed=False
        self.phase='prepare';self.failure='';self.result='running';self.offset=0.
        self.origin=state.position[:] if state is not None else None
        self.ground_origin={k:p[2] for k,p in state.feet.items()} if state is not None else None
        self.flight=self.max_flight=self.landing_elapsed=self.healthy=self.hold_time=0.
        return True

    def fail(self,reason):
        self.failure=reason;self.result='failed';self.active=False
        self.completed=False;self.phase='failed';self.offset=0.;self.vertical_rate=.012

    def cancel(self):
        if self.active:self.fail('cancelled_by_operator')

    def update(self,dt,state=None,recovery='WALK'):
        if not self.active:return self.offset
        self.elapsed+=max(0.,dt)
        count=sum(state.contacts.values()) if state is not None else 6
        tilt=max(abs(v) for v in state.rpy[:2]) if state is not None else 0.
        if recovery=='SAFE_STOP' or tilt>math.radians(30):self.fail('unsafe_state');return self.offset
        if self.name in self.MISSIONS:
            if self.phase!='settle':self.phase='travel'
            if self.origin is None or state is None:self.fail('missing_state');return self.offset
            progress=math.dist(state.position[:2],self.origin[:2])
            dz=state.position[2]-self.origin[2]
            reached=(self.name=='step_up' and dz>.022 and all(state.feet[k][2]-self.ground_origin[k]>.020 for k in state.feet) or
                     self.name=='step_down' and dz<-.022 and all(state.feet[k][2]-self.ground_origin[k]<-.020 for k in state.feet) or
                     self.name=='gap_cross' and progress>.75 or
                     self.name=='recovery' and recovery=='WALK' and self.elapsed>.5)
            if reached:self.phase='settle'
            if self.phase=='settle':self.hold_time+=dt
            if self.phase=='settle' and count==6 and self.hold_time>=1.:
                self.completed=True;self.active=False;self.phase='idle';self.result='passed'
            if self.elapsed>120 or progress>1.5:self.fail('mission_timeout_or_no_height_event')
            return 0.
        if self.name!='airborne_jump_experimental' and count<4:
            self.healthy+=dt
            if self.healthy>.08:self.fail('pose_contact_lost');return self.offset
        else:self.healthy=0.
        down,hold,up=self.DURATIONS[self.name];total=down+hold+up
        if self.name=='stand':
            self.vertical_rate=.08
            self.offset=self.start_offset*(1-quintic(self.elapsed/(down+up)))
            self.phase='rise'
            if self.elapsed>=down+up:self.offset=0.;self.active=False;self.completed=True;self.phase='idle';self.result='passed'
            return self.offset
        if self.name=='crouch' and self.elapsed>=down+hold:
            self.offset=-.025;self.vertical_rate=.06;self.active=False;self.completed=True;self.phase='idle';self.result='passed'
            return self.offset
        if self.elapsed<down:
            self.phase='compress';self.vertical_rate=.06;self.offset=-.025*quintic(self.elapsed/down)
        elif self.elapsed<down+hold:
            self.phase='hold';self.vertical_rate=.03;self.offset=-.025
        elif self.elapsed<total:
            self.phase='extend';u=(self.elapsed-down-hold)/up
            self.vertical_rate=.45 if self.name=='airborne_jump_experimental' else .20 if self.name=='body_hop' else .06
            self.offset=(-.025+.070*quintic(u)) if self.name in ('body_hop','airborne_jump_experimental') else -.025*(1-quintic(u))
        elif self.name=='body_hop' and self.elapsed<total+.7:
            self.phase='return';self.vertical_rate=.12;self.offset=.045*(1-quintic((self.elapsed-total)/.7))
        elif self.name=='airborne_jump_experimental':
            self.phase='landing';self.offset=0.;self.vertical_rate=.08
            if self.elapsed>total+2.:
                if self.max_flight<.1:self.fail('flight_under_100ms')
                elif tilt>math.radians(10) or count!=6:self.fail('landing_unstable')
                else:self.active=False;self.completed=True;self.phase='idle';self.result='passed'
        else:
            self.offset=0.;self.vertical_rate=.012;self.phase='idle';self.active=False;self.completed=True;self.result='passed'
        self.flight=self.flight+dt if count==0 else 0.
        self.max_flight=max(self.max_flight,self.flight)
        return self.offset

    def travel_command(self):
        if self.active and self.name in self.MISSIONS and self.phase!='settle' and self.name!='recovery':return [1.,0.,0.]
        return [0.,0.,0.]

    def telemetry(self):
        return dict(name=self.name,phase=self.phase,active=self.active,completed=self.completed,
                    elapsed_s=self.elapsed,offset_m=self.offset,vertical_rate_m_s=self.vertical_rate,
                    result=self.result,failure=self.failure,max_estimated_flight_s=self.max_flight)
