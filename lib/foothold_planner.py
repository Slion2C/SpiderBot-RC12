"""Symmetric footprint search and whole swing workspace validation."""
import math
from frames import to_body,unrotate
from kinematics import inverse,body_to_leg,hip,rotate
from contact_reflex import Swing


class FootholdPlanner:
    def __init__(self,cfg,grid):self.cfg,self.grid=cfg,grid

    def choose(self,leg,desired,current,body,rpy,now,terrain,velocity=None,nominal_duration=.72,stance_duration=0.):
        if not terrain:
            velocity=velocity or [0.,0.,0.]
            lift=self.cfg.get('flat_swing_height',.006)
            trajectory=Swing(current,desired,1.,lift,[0,0,1])
            qs=[]
            try:
                for i in range(41):
                    fraction=i/40
                    p=current if i==0 else trajectory.update(.025,False,current)
                    if i==40:p=desired
                    t=nominal_duration*fraction
                    future_dx,future_dy=rotate(velocity[0]*t,velocity[1]*t,rpy[2]+velocity[2]*t/2)
                    future=[body[0]+future_dx,body[1]+future_dy,body[2]]
                    attitude=[rpy[0],rpy[1],rpy[2]+velocity[2]*t]
                    ankle=[p[0],p[1],p[2]+self.cfg['foot_radius']]
                    qs.append(inverse(body_to_leg(to_body(ankle,future,attitude),leg,self.cfg),self.cfg))
                sample_dt=nominal_duration/40
                speeds=[[(b-a)/sample_dt for a,b in zip(u,v)] for u,v in zip(qs,qs[1:])]
                accelerations=[[(b-a)/sample_dt for a,b in zip(u,v)] for u,v in zip(speeds,speeds[1:])]
                duration=nominal_duration*max(1.,1.1*max(abs(x) for v in speeds for x in v)/self.cfg['max_velocity'],
                    math.sqrt(1.1*max(abs(x) for v in accelerations for x in v)/self.cfg['motor_acceleration']))
                if duration>4:return None
            except ValueError:return None
            return {'point':desired[:],'normal':[0,0,1],'lift':lift,'coverage':1.,'duration':duration}
        candidates=[]
        velocity=velocity or [0.,0.,0.]
        offsets=sorted(((x*.01,y*.01) for x in range(-6,7) for y in range(-6,7)),key=lambda p:p[0]**2+p[1]**2)
        for dx,dy in offsets:
            x,y=desired[0]+dx,desired[1]+dy
            center_sample=self.grid.sample(x,y,now)
            if not center_sample or not -.052<=center_sample[0]-current[2]<=.052:continue
            body_point=to_body([x,y,desired[2]],body,rpy)
            hx,hy=hip(leg,self.cfg)
            heading=math.atan2(body_point[1]-hy,body_point[0]-hx)+rpy[2]
            patch=self.grid.patch(x,y,now,heading)
            if not patch:continue
            z=patch['height']
            if not -.045<=z-current[2]<=.045:continue
            p=[x,y,z]
            peak=max(current[2],z)+self.cfg.get('terrain_swing_clearance',.018)
            corridor=[]
            # Preview the swept sole width. Unknown path cells remain unknown;
            # the landing must always have a complete observed footprint.
            for fraction in (.15,.3,.45,.6,.75,.9):
                for lateral in (-.019,0.,.019):
                    xx=current[0]+(x-current[0])*fraction
                    yy=current[1]+(y-current[1])*fraction+lateral
                    sample=self.grid.sample(xx,yy,now)
                    if sample:
                        corridor.append(sample)
                        peak=max(peak,sample[0]+.018)
            # Only a fully observed, low-variance level corridor may use a
            # lower swing. Steps, gaps and unknown cells retain the high arc.
            flat_lift=self.cfg.get('terrain_flat_swing_height')
            if (flat_lift is not None and len(corridor)==18 and abs(z-current[2])<.004
                    and max(abs(v) for v in rpy[:2])<math.radians(3)
                    and max(v[0] for v in corridor+[ [z,0.], [current[2],0.] ])-
                        min(v[0] for v in corridor+[ [z,0.], [current[2],0.] ])<.004
                    and all(len(v)>1 and v[1]<.000006 for v in corridor)):
                peak=max(current[2],z,max(v[0] for v in corridor))+flat_lift
            if peak-max(current[2],z)>.06:continue
            try:
                for fraction in (0.,.25,.5,.75,1.):
                    test=[current[i]+(p[i]-current[i])*fraction for i in range(3)]
                    test[2]=peak if 0<fraction<1 else test[2]
                    b=to_body([test[0],test[1],test[2]+self.cfg['foot_radius']],body,rpy)
                    inverse(body_to_leg(b,leg,self.cfg),self.cfg)
                trajectory=Swing(current,p,1.,peak-max(current[2],z),patch['normal'])
                qs=[]
                for i in range(41):
                    test=current if i==0 else trajectory.update(.025,False,current)
                    if i==40:test=p
                    ankle=[test[j]+self.cfg['foot_radius']*patch['normal'][j] for j in range(3)]
                    t=nominal_duration*i/40
                    future_dx,future_dy=rotate(velocity[0]*t,velocity[1]*t,rpy[2]+velocity[2]*t/2)
                    future=[body[0]+future_dx,body[1]+future_dy,body[2]]
                    attitude=[rpy[0],rpy[1],rpy[2]+velocity[2]*t]
                    qs.append(inverse(body_to_leg(to_body(ankle,future,attitude),leg,self.cfg),self.cfg))
                sample_dt=nominal_duration/40
                velocities=[[(b-a)/sample_dt for a,b in zip(u,v)] for u,v in zip(qs,qs[1:])]
                accelerations=[[(b-a)/sample_dt for a,b in zip(u,v)] for u,v in zip(velocities,velocities[1:])]
                duration=nominal_duration*max(1.,1.15*max(abs(v) for row in velocities for v in row)/self.cfg['max_velocity'],
                             math.sqrt(1.15*max(abs(v) for row in accelerations for v in row)/self.cfg['motor_acceleration']))
                if duration>4:continue
                if stance_duration:
                    for fraction in (0.,.25,.5,.75,1.):
                        t=nominal_duration+stance_duration*fraction
                        future_dx,future_dy=rotate(velocity[0]*t,velocity[1]*t,rpy[2]+velocity[2]*t/2)
                        future=[body[0]+future_dx,body[1]+future_dy,body[2]]
                        attitude=[rpy[0],rpy[1],rpy[2]+velocity[2]*t]
                        ankle=[p[j]+self.cfg['foot_radius']*patch['normal'][j] for j in range(3)]
                        q_future=inverse(body_to_leg(to_body(ankle,future,attitude),leg,self.cfg),self.cfg)
                        if any(not math.radians(lo+3)<=q<=math.radians(hi-3) for q,(lo,hi) in zip(q_future,self.cfg['joint_limits_deg'])):
                            raise ValueError('next_stance_workspace')
            except ValueError:continue
            score=math.hypot(dx,dy)+patch['spread']*2+abs(z-current[2])*.1
            candidates.append((score,{'point':p,'normal':patch['normal'],'lift':peak-max(current[2],z),'coverage':patch['coverage'],'duration':duration}))
            if len(candidates)>=5 and abs(dx)+abs(dy)>.035:break
        return min(candidates,key=lambda p:p[0])[1] if candidates else None
