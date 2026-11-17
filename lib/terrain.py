"""Local depth perception and five-support wave walking. No world geometry input."""
import math
from statistics import median
from kinematics import LEGS, ORDER, neutral, rotate, inverse, body_to_leg, support_point, smooth, interpolate
from frames import to_local,depth_point


class DepthMap:
    def __init__(self,cfg):
        self.cfg=cfg
        self.samples=[]
        self.frames=0

    def ingest(self,image,center,yaw,body_z,rpy=None):
        n=self.cfg['depth_size']
        f=n/(2*math.tan(self.cfg['depth_fov']/2))
        samples=[]
        for v in range(0,n,2):
            for u in range(0,n,2):
                d=image[v*n+u]
                if not math.isfinite(d) or not .04<d<.8:continue
                bx,by,bz=depth_point(u,v,d,n,self.cfg['depth_fov'],self.cfg['depth_mast_height'])
                # Low-tilt height-map approximation. Ignore upper structure;
                # lower quantiles in height() reduce foreground leg returns.
                if bz>-.045 or abs(bx)>.45 or abs(by)>.40:continue
                samples.append(tuple(to_local([bx,by,bz],[*center,body_z],rpy or [0,0,yaw])))
        self.samples=samples
        self.frames+=1

    def height(self,x,y,reference=0.,radius=.030):
        p=[(a,b,z) for a,b,z in self.samples if (a-x)**2+(b-y)**2<=radius**2
           and abs(z-reference)<.09]
        if len(p)<3:return None
        values=sorted(z for _,_,z in p)
        # Lower returns reject foreground leg occlusion. A wide height spread
        # marks an edge or an occluded patch; do not treat it as a flat foothold.
        z=values[len(values)//4]
        spread=values[int((len(values)-1)*.75)]-values[len(values)//4]
        return (z,spread,len(p))


class TerrainCrawl:
    def __init__(self,cfg):
        self.cfg=cfg
        self.center=[0.,0.]
        self.nominal=[0.,0.]
        self.yaw=0.
        self.body_z=cfg['stance_height']+cfg['foot_radius']
        self.feet={k:[*neutral(k,cfg)[:2],cfg['foot_radius']] for k in LEGS}
        self.phase='stand'
        self.index=0
        self.elapsed=0.
        self.slot=cfg['terrain_cycle_seconds']/6
        self.active=False
        self.swing_legs=()
        self.depth=DepthMap(cfg)
        self.contacts={k:True for k in LEGS}
        self.blocked=''
        self.body_start_z=self.body_z
        self.body_target_z=self.body_z
        self.max_ground=0.
        self.min_ground=0.
        self.steps=0
        self.waiting=0.
        self.halted=False

    def observe(self,image,contacts,actual_center=None,actual_body_z=None,rpy=None):
        self.contacts=contacts
        if image:self.depth.ingest(image,actual_center or self.center,self.yaw,
                                   actual_body_z if actual_body_z is not None else self.body_z,rpy)

    def begin(self,command):
        if self.halted:return False
        leg=ORDER[self.index]
        v=command[0]*self.cfg['terrain_step_length']/self.cfg['terrain_cycle_seconds']
        w=command[1]*.055
        lateral=(command[2] if len(command)>2 else 0)*self.cfg['terrain_step_length']/self.cfg['terrain_cycle_seconds']
        vx,vy=rotate(v,lateral,self.yaw)
        candidate_nominal=[self.nominal[0]+vx*self.slot,self.nominal[1]+vy*self.slot]
        candidate_yaw=self.yaw+w*self.slot
        n=neutral(leg,self.cfg)
        x,y=rotate(n[0],n[1],candidate_yaw+w*self.slot*2.5)
        desired=[candidate_nominal[0]+x+vx*self.slot*2.5,candidate_nominal[1]+y+vy*self.slot*2.5]
        current=self.feet[leg]
        ground=current[2]-self.cfg['foot_radius']
        candidates=[]
        for dx,dy in ((0,0),(.012,0),(-.012,0),(0,.012),(0,-.012),(.024,0),(-.024,0)):
            sample=self.depth.height(desired[0]+dx,desired[1]+dy,ground)
            if sample is None:continue
            height,spread,count=sample
            rise=height-ground
            if not -self.cfg['terrain_max_drop']<=rise<=self.cfg['terrain_max_rise']:continue
            if spread>.018:continue
            # A fixed sensor/solver bias must not accumulate every gait cycle.
            if abs(height-ground)<.004:height=ground
            candidates.append((abs(dx)+abs(dy)+spread*2,[desired[0]+dx,desired[1]+dy,height+self.cfg['foot_radius']]))
        if not candidates:
            self.blocked='no_safe_foothold'
            return False
        self.blocked=''
        target=min(candidates,key=lambda x:x[0])[1]
        # Refuse a new swing if the whole trajectory would exceed the leg's
        # workspace. This leaves the robot standing, rather than faulting midair.
        apex=max(current[2],target[2])+self.cfg['terrain_step_height']
        for z in (current[2],target[2],apex):
            tx,ty=rotate(target[0]-candidate_nominal[0],target[1]-candidate_nominal[1],-candidate_yaw)
            try:inverse(body_to_leg([tx,ty,z-self.body_z],leg,self.cfg),self.cfg)
            except ValueError:
                self.blocked='foothold_outside_workspace'
                return False
        self.nominal=candidate_nominal
        self.start_center=self.center[:]
        support=[self.feet[k][:2] for k in LEGS if k!=leg]
        # Five support feet, convex hull reduces unnecessary lateral shifts.
        self.target_center=support_point(hull(support),self.nominal,self.cfg['support_margin'])
        self.start_yaw=self.yaw
        self.target_yaw=candidate_yaw
        self.start_foot=current[:]
        self.target_foot=target
        self.body_start_z=self.body_z
        grounds=[p[2]-self.cfg['foot_radius'] for p in self.feet.values()]
        self.body_target_z=sum(grounds)/6+self.cfg['stance_height']+self.cfg['foot_radius']
        self.swing_legs=(leg,)
        self.elapsed=0.
        self.active=True
        self.waiting=0.
        return True

    def update(self,dt,command):
        if not self.active and self.depth.frames>0 and any(abs(v)>1e-8 for v in command):self.begin(command)
        if self.active:
            self.elapsed+=dt
            t=min(self.elapsed/self.slot,1.)
            leg=self.swing_legs[0]
            if .30<=t<.35 and sum(self.contacts[k] for k in LEGS if k!=leg)<3:
                self.elapsed=.30*self.slot-dt
                t=.299999
                self.waiting+=dt
                if self.waiting>3.:
                    self.blocked='insufficient_support'
                    self.halted=True
                    self.active=False
                    self.phase='blocked'
                    self.swing_legs=()
                    return self.update(0.,[0,0,0])
            if t<.30:
                self.phase='shift'
                u=smooth(t/.30)
                self.center=interpolate(self.start_center,self.target_center,u)
                self.yaw=self.start_yaw+(self.target_yaw-self.start_yaw)*u
                self.body_z=self.body_start_z+(self.body_target_z-self.body_start_z)*u
            elif t<.88:
                self.phase='swing'
                u=(t-.30)/.58
                # Lift before translating over a vertical riser; lower only after
                # horizontal transfer, rather than dragging through a step face.
                apex=max(self.start_foot[2],self.target_foot[2])+self.cfg['terrain_step_height']
                if u<.25:
                    self.feet[leg]=self.start_foot[:]
                    self.feet[leg][2]+=(apex-self.start_foot[2])*smooth(u/.25)
                elif u<.72:
                    self.feet[leg]=interpolate(self.start_foot,self.target_foot,smooth((u-.25)/.47))
                    self.feet[leg][2]=apex
                else:
                    self.feet[leg]=self.target_foot[:]
                    self.feet[leg][2]=apex+(self.target_foot[2]-apex)*smooth((u-.72)/.28)
            else:
                self.phase='touchdown'
                self.feet[leg]=self.target_foot[:]
                if not self.contacts[leg]:
                    self.target_foot[2]-=.012*dt
            if t>=1.:
                self.feet[leg]=self.target_foot[:]
                self.max_ground=max(self.max_ground,self.target_foot[2]-self.cfg['foot_radius'])
                self.min_ground=min(self.min_ground,self.target_foot[2]-self.cfg['foot_radius'])
                self.active=False
                self.index=(self.index+1)%6
                self.steps+=1
        else:
            self.phase='blocked' if self.blocked else 'stand'
            self.swing_legs=()
        targets={}
        for leg,p in self.feet.items():
            x,y=rotate(p[0]-self.center[0],p[1]-self.center[1],-self.yaw)
            targets[leg]=inverse(body_to_leg([x,y,p[2]-self.body_z],leg,self.cfg),self.cfg)
        return targets


def hull(points):
    p=sorted(set(tuple(x) for x in points))
    def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    low=[]
    for x in p:
        while len(low)>=2 and cross(low[-2],low[-1],x)<=0:low.pop()
        low.append(x)
    high=[]
    for x in reversed(p):
        while len(high)>=2 and cross(high[-2],high[-1],x)<=0:high.pop()
        high.append(x)
    return [list(x) for x in low[:-1]+high[:-1]]
