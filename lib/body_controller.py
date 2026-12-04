"""Bounded body references and full pose inverse kinematics."""
import math
from statistics import median
from frames import to_body,unrotate
from kinematics import LEGS,BASE_YAW,inverse,body_to_leg,rotate


class BodyController:
    def __init__(self,cfg):
        self.cfg=cfg
        self.position=[0.,0.,cfg['stance_height']+cfg['foot_radius']]
        self.rpy=[0.,0.,0.]
        self.velocity=[0.,0.,0.]
        self.limited=''
        self.initialized=False
        self.height_override=None
        # Morph sets this while the chassis is changing stance. None keeps the
        # 12 mm/s body rate used by every existing caller.
        self.vertical_rate=None
        # Zero bias keeps every existing caller identical. Morph writes these
        # before Locomotion.update, which passes them back in.
        self.rpy_offset=(0.0,0.0,0.0)
        self.xy_offset=(0.0,0.0)

    def update(self,dt,command,state,ground,enabled=True,normal=None,vertical_offset=0.,vertical_rate=None,rpy_offset=(0.0,0.0,0.0),xy_offset=(0.0,0.0)):
        self.rpy_offset=(float(rpy_offset[0]),float(rpy_offset[1]),float(rpy_offset[2]))
        self.xy_offset=(float(xy_offset[0]),float(xy_offset[1]))
        if not self.initialized:
            self.position=state.position[:]
            self.rpy=[0.,0.,state.rpy[2]]
            self.initialized=True
        desired=list(command) if enabled else [0.,0.,0.]
        self.limited=''
        if math.dist(self.position[:2],state.position[:2])>.030:
            desired=[0.,0.,0.]
            self.limited='body_tracking'
        if abs(math.atan2(math.sin(self.rpy[2]-state.rpy[2]),math.cos(self.rpy[2]-state.rpy[2])))>math.radians(10):
            desired=[0.,0.,0.]
            self.limited='yaw_tracking'
        for i in range(3):
            rate=self.cfg['motion_acceleration'] if i<2 else self.cfg.get('yaw_acceleration',.4)
            self.velocity[i]+=max(-rate*dt,min(rate*dt,desired[i]-self.velocity[i]))
        vx,vy=rotate(self.velocity[0],self.velocity[1],self.rpy[2])
        self.position[0]+=vx*dt
        self.position[1]+=vy*dt
        self.rpy[2]+=self.velocity[2]*dt
        target=ground+(self.height_override if self.height_override is not None else self.cfg['stance_height'])+self.cfg['foot_radius']+vertical_offset
        rate=self.cfg.get('body_vertical_rate',.012) if vertical_rate is None else max(.005,float(vertical_rate))
        self.position[2]+=max(-rate*dt,min(rate*dt,target-self.position[2]))
        # Follow half of a measured, persistent slope, bounded to +/-8 degrees.
        target_rpy=[0.,0.]
        if normal:
            n=unrotate(normal,[0.,0.,self.rpy[2]])
            target_rpy=[-.5*math.atan2(n[1],n[2]),.5*math.atan2(n[0],n[2])]
        att_rate=self.cfg.get('slope_attitude_rate',.08)
        for i in range(2):
            target=max(-.14,min(.14,target_rpy[i]))
            self.rpy[i]+=max(-att_rate*dt,min(att_rate*dt,target-self.rpy[i]))

    def _solve_with_offsets(self,feet,normals,suspensions,measured_pose,swing,effective,lengths,rpy_off,xy_off,check_limits=False):
        result={}
        ankles={}
        ox,oy=rotate(xy_off[0],xy_off[1],self.rpy[2])
        biased=([self.position[0]+ox,self.position[1]+oy,self.position[2]],
                [self.rpy[0]+rpy_off[0],self.rpy[1]+rpy_off[1],self.rpy[2]+rpy_off[2]])
        for leg,p in feet.items():
            position,attitude=(measured_pose if measured_pose is not None and leg in swing else biased)
            normal=normals.get(leg,[0,0,1])
            ankle=[p[i]+self.cfg['foot_pad_size'][2]*normal[i] for i in range(3)]
            b=to_body(ankle,position,attitude)
            lengths[2]=self.cfg['lengths'][2]+suspensions[leg]
            q=inverse(body_to_leg(b,leg,self.cfg),effective)
            if check_limits:
                for angle,(lo,hi) in zip(q,self.cfg['joint_limits_deg']):
                    if not math.radians(lo+1.5)<=angle<=math.radians(hi-1.5):
                        raise ValueError('joint_limit')
            n=unrotate(normal,attitude)
            radial=n[0]*math.cos(BASE_YAW[leg]+q[0])+n[1]*math.sin(BASE_YAW[leg]+q[0])
            qa=math.atan2(radial,n[2])-q[1]-q[2]
            if not -2.9<=qa<=1.3:raise ValueError('ankle_workspace')
            result[leg]=q
            ankles[leg]=qa
        return result,ankles

    def solve(self,feet,normals,suspensions,measured_pose=None,swing=()):
        # One reusable copy per call: only the tibia length varies by suspension.
        effective=dict(self.cfg)
        lengths=list(self.cfg['lengths'])
        effective['lengths']=lengths
        has_rpy_off=any(abs(v)>1e-6 for v in self.rpy_offset)
        try:
            return self._solve_with_offsets(feet,normals,suspensions,measured_pose,swing,
                                            effective,lengths,self.rpy_offset,self.xy_offset,has_rpy_off)
        except ValueError:
            if not has_rpy_off:
                raise
            # When body-gimbal attitude offset exceeds current stance reach (e.g.
            # parked mid-stride on uneven terrain steps), clamp the attitude scale
            # smoothly inside the feasible 6-leg kinematic workspace instead of faulting.
            base=self._solve_with_offsets(feet,normals,suspensions,measured_pose,swing,
                                          effective,lengths,(0.,0.,0.),self.xy_offset,False)
            lo,hi=0.,1.
            best=base
            for _ in range(10):
                mid=.5*(lo+hi)
                scaled=(self.rpy_offset[0]*mid,self.rpy_offset[1]*mid,self.rpy_offset[2]*mid)
                try:
                    best=self._solve_with_offsets(feet,normals,suspensions,measured_pose,swing,
                                                  effective,lengths,scaled,self.xy_offset,True)
                    lo=mid
                except ValueError:
                    hi=mid
            return best

    def preview(self,feet,normals,suspensions,horizons,velocity,excluded=()):
        position,rpy=self.position,self.rpy
        try:
            for leg,p in feet.items():
                if leg in excluded:continue
                for fraction in (.25,.5,.75,1.):
                    t=horizons[leg]*fraction
                    x,y=rotate(velocity[0]*t,velocity[1]*t,rpy[2]+velocity[2]*t/2)
                    self.position=[position[0]+x,position[1]+y,position[2]]
                    self.rpy=[rpy[0],rpy[1],rpy[2]+velocity[2]*t]
                    q,_=self.solve({leg:p},{leg:normals[leg]},suspensions)
                    for angle,(lo,hi) in zip(q[leg],self.cfg['joint_limits_deg']):
                        if not math.radians(lo+3)<=angle<=math.radians(hi-3):return False
            return True
        except ValueError:return False
        finally:self.position,self.rpy=position,rpy
