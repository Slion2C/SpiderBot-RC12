"""Contact-anchor odometry. No planned feet or Supervisor data are inputs."""
from collections import deque
from statistics import median
import math
from frames import foot_body,to_local,mass_center
from kinematics import LEGS,rotate_rpy


class StateEstimator:
    def __init__(self,cfg,known_flat=False):
        self.cfg=cfg
        self.known_flat=known_flat
        self.flat_plane=None
        self.position=[0.,0.,cfg['stance_height']+cfg['foot_radius']]
        self.rpy=[0.,0.,0.]
        self.velocity=[0.,0.,0.]
        self.anchors={}
        self.contacts={k:False for k in LEGS}
        self.contact_times={k:0. for k in LEGS}
        self.feet={}
        self.body_feet={}
        self.residuals={k:0. for k in LEGS}
        self.confident=False
        self.uncertainty=.003
        self.history=deque(maxlen=40)
        self.com=self.position[:]
        self.reanchored=set()
        self.slip_times={k:0. for k in LEGS}
        self.slip_repairs={k:0 for k in LEGS}
        self.last_candidate={}

    def update(self,now,dt,rpy,angles,ankles,rolls,suspensions,raw_contacts,swing=(),ground_hint=None):
        self.reanchored=set()
        self.rpy=list(rpy)
        self.body_feet={leg:foot_body(leg,angles[leg],ankles[leg],rolls[leg],suspensions[leg],self.cfg) for leg in LEGS}
        for leg in LEGS:
            self.contact_times[leg]=self.contact_times[leg]+dt if raw_contacts[leg] else 0.
            self.contacts[leg]=self.contact_times[leg]>=self.cfg['contact_debounce']
        candidates=[]
        for leg in LEGS:
            if not self.contacts[leg] or leg in swing:
                self.anchors.pop(leg,None)
                self.slip_times[leg]=0.
                if leg in swing:self.slip_repairs[leg]=0
                continue
            if leg in self.anchors:
                p=rotate_rpy(self.body_feet[leg],self.rpy)
                candidates.append((leg,[self.anchors[leg][i]-p[i] for i in range(3)]))
        old=self.position[:]
        if len(candidates)>=3:
            center=[median(p[i] for _,p in candidates) for i in range(3)]
            valid=[]
            for leg,p in candidates:
                self.residuals[leg]=math.dist(p,center)
                if self.residuals[leg]<.012:valid.append(p)
                else:self.contacts[leg]=False
                if self.residuals[leg]>=.012:
                    stable=leg in self.last_candidate and math.dist(p,self.last_candidate[leg])<.0002
                    self.slip_times[leg]=self.slip_times[leg]+dt if stable else 0.
                else:self.slip_times[leg]=0.
                self.last_candidate[leg]=p[:]
            if len(valid)>=3:
                self.position=[median(p[i] for p in valid) for i in range(3)]
                self.uncertainty=min(.03,.002+max(math.dist(p,self.position) for p in valid))
                self.confident=True
                # Only re-establish one independently rejected anchor per stance,
                # after other feet locate the body and the loaded foot settles.
                for leg,p in candidates:
                    if self.slip_times[leg]>=.25 and self.slip_repairs[leg]==0:
                        measured=to_local(self.body_feet[leg],self.position,self.rpy)
                        self.anchors[leg]=measured
                        self.contacts[leg]=True
                        self.reanchored.add(leg)
                        self.slip_repairs[leg]+=1
                        self.slip_times[leg]=0.
            else:self.confident=False
        else:self.confident=len(self.anchors)>=3
        if self.known_flat and now>=1. and self.confident:
            # A flat-world measurement model: the lowest physical pad corner
            # touches one persistent plane. Sole centres can rock at landing;
            # freezing their initial Z accumulates a bias every gait cycle.
            # No planned heights, map heights or Supervisor pose are inputs.
            offsets={}
            sx,sy,_=self.cfg['foot_pad_size']
            for leg in LEGS:
                if not self.contacts[leg] or leg in swing:continue
                q=angles[leg]
                from kinematics import BASE_YAW
                rotation=[rolls[leg],q[1]+q[2]+ankles[leg],BASE_YAW[leg]+q[0]]
                ax=rotate_rpy(rotate_rpy([1,0,0],rotation),self.rpy)
                ay=rotate_rpy(rotate_rpy([0,1,0],rotation),self.rpy)
                center=rotate_rpy(self.body_feet[leg],self.rpy)
                offsets[leg]=(center[2],abs(ax[2])*sx/2+abs(ay[2])*sy/2)
            if len(offsets)>=3:
                relative=median(z-extent for z,extent in offsets.values())
                if self.flat_plane is None:self.flat_plane=self.position[2]+relative
                self.position[2]=self.flat_plane-relative
                for leg,(z,extent) in offsets.items():
                    if leg in self.anchors:self.anchors[leg][2]=self.flat_plane+extent
        self.velocity=[.85*self.velocity[i]+.15*(self.position[i]-old[i])/dt for i in range(3)]
        # Bounded pull toward a calibrated absolute ground reference: contact-anchor
        # odometry alone drifts 15~19 mm per metre climbed.
        if ground_hint is not None and self.confident:
            err=ground_hint+self.cfg['stance_height']+self.cfg['foot_radius']-self.position[2]
            self.position[2]+=max(-.00008,min(.00008,.01*err))
        self.feet={leg:to_local(p,self.position,self.rpy) for leg,p in self.body_feet.items()}
        self.com=to_local(mass_center(angles,ankles,rolls,suspensions,self.cfg),self.position,self.rpy)
        for leg in LEGS:
            if self.contacts[leg] and leg not in swing and leg not in self.anchors:
                self.anchors[leg]=self.feet[leg][:]
        self.history.append((now,self.position[:],self.rpy[:]))
        return self

    def apply_wheel_odometry(self,now,dt,rpy,vx_body,wheel_z):
        """Planar dead reckoning from wheel speed and IMU yaw. Z is the wheel stance."""
        self.rpy=list(rpy)
        old=self.position[:]
        yaw=rpy[2]
        self.position[0]+=math.cos(yaw)*vx_body*dt
        self.position[1]+=math.sin(yaw)*vx_body*dt
        self.position[2]=wheel_z
        if dt>0:
            self.velocity=[.85*self.velocity[i]+.15*(self.position[i]-old[i])/dt for i in range(3)]
        self.confident=True
        self.history.append((now,self.position[:],self.rpy[:]))
        return self

    def reanchor_from_feet(self,rpy,q,qa,qr,suspension):
        """Rebuild contact anchors after the wheels hand the body back to the feet."""
        self.rpy=list(rpy)
        self.body_feet={leg:foot_body(leg,q[leg],qa[leg],qr[leg],suspension[leg],self.cfg) for leg in LEGS}
        self.feet={leg:to_local(p,self.position,self.rpy) for leg,p in self.body_feet.items()}
        for leg in LEGS:
            self.anchors[leg]=self.feet[leg][:]
            self.contacts[leg]=True
            self.contact_times[leg]=self.cfg['contact_debounce']
            self.residuals[leg]=0.
            self.slip_times[leg]=0.
        self.confident=True
        stamp=self.history[-1][0] if self.history else 0.
        self.history.append((stamp,self.position[:],self.rpy[:]))
        return self

    def pose_at(self,timestamp):
        if not self.history:return self.position,self.rpy
        _,pos,rpy=min(self.history,key=lambda p:abs(p[0]-timestamp))
        return pos,rpy
