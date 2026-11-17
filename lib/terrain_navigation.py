"""Conservative map/range candidate selection; unknown space is not free."""
import math
from kinematics import LEGS,neutral,rotate,hip


class TerrainNavigator:
    def __init__(self,cfg):
        self.cfg=cfg;self.state='cruise';self.elapsed=0.;self.turns=0
        self.command=[0.,0.,0.];self.start=None;self.next_map=0.;self.cache={}
        self.goal=cfg.get('mission_goal')
        self.clear_for=0.
        self.bypass_start=None
        self.bypass_heading=0.

    def cruise(self,state):
        if self.goal is None:return [.8,0.,0.]
        dx,dy=self.goal[0]-state.position[0],self.goal[1]-state.position[1]
        if math.hypot(dx,dy)<.06:
            self.state='arrived'
            return [0.,0.,0.]
        error=math.atan2(math.sin(math.atan2(dy,dx)-state.rpy[2]),math.cos(math.atan2(dy,dx)-state.rpy[2]))
        turn=max(-1.,min(1.,error*2.))
        if abs(error)>.25:
            key='turn_left' if turn>0 else 'turn_right'
            return [0.,turn,0.] if self.cache.get(key) else [0.,0.,0.]
        return [.8*max(0.,math.cos(error)),turn,0.]

    def safe(self,command,state,loco):
        vx,wz,vy=command
        for leg in LEGS:
            n=neutral(leg,self.cfg)
            x,y=rotate(n[0],n[1],wz*.25)
            x,y=rotate(x+vx*.06,y+vy*.06,state.rpy[2])
            heading=state.rpy[2]+math.atan2(n[1]-hip(leg,self.cfg)[1],n[0]-hip(leg,self.cfg)[0])
            found=False
            for dx,dy in ((0.,0.),(.02,0.),(-.02,0.),(0.,.02),(0.,-.02),(.04,0.),(-.04,0.),(0.,.04),(0.,-.04)):
                patch=loco.grid.patch(state.position[0]+x+dx,state.position[1]+y+dy,state.history[-1][0],heading)
                if patch and abs(patch['height']-state.feet[leg][2])<=.045:
                    found=True;break
            if not found:return False
        # Leading body corners must have observed clearance under the chassis.
        sx,sy=self.cfg['body_size'][:2]
        for side in (-1,1):
            x=vx*.06+(sx/2 if vx>=0 else -sx/2)
            y=vy*.06+side*sy/2
            x,y=rotate(x,y,state.rpy[2])
            cell=loco.grid.sample(state.position[0]+x,state.position[1]+y,state.history[-1][0],.009)
            if cell is None or cell[0]>state.position[2]-.04:return False
        return True

    def update(self,dt,ranges,state,loco):
        self.elapsed+=dt
        now=state.history[-1][0] if state.history else 0.
        if not state.confident or loco.recovery.state=='SAFE_STOP':
            self.state='blocked';return [0.,0.,0.]
        if now>=self.next_map:
            self.next_map=now+.128
            self.cache={key:self.safe(cmd,state,loco) for key,cmd in
                        [('forward',[1,0,0]),('left',[0,0,1]),('right',[0,0,-1]),('back',[-1,0,0]),('turn_left',[0,1,0]),('turn_right',[0,-1,0])]}
        front=min(ranges[k] for k in ('front','front_left','front_right'))
        clear=front>self.cfg['obstacle_release_distance'] and self.cache.get('forward',False)
        self.clear_for=self.clear_for+dt if clear else 0.
        if self.state=='blocked':
            # New observations may resolve an unknown patch. A locomotion
            # safety lock still returns above and cannot be cleared here.
            if self.clear_for<.25:return [0.,0.,0.]
            self.state='brake';self.elapsed=0.
        if self.state=='arrived':return [0.,0.,0.]
        if self.state=='cruise':
            if front>self.cfg['obstacle_stop_distance'] and self.cache.get('forward',False):return self.cruise(state)
            self.state='brake';self.elapsed=0.
        if self.state=='brake':
            if math.hypot(*state.velocity[:2])>.003 or loco.swings:return [0,0,0]
            if clear:self.state='cruise';return self.cruise(state)
            choices=[]
            for direction,sign in (('left',1),('right',-1)):
                if ranges[direction]>.45 and self.cache.get(direction):choices.append((ranges[direction],[0,0,sign*.6],'evade'))
                if self.cache.get('turn_'+direction):choices.append((ranges[direction]-.1,[0,sign,0],'turn'))
            if self.cache.get('back'):choices.append((.1,[-.5,0,0],'evade'))
            if not choices:self.state='blocked';return [0,0,0]
            _,self.command,self.state=max(choices,key=lambda x:x[0])
            self.start=state.position[:2];self.elapsed=0.
            if self.state=='turn':self.turns+=1
        if self.state=='bypass':
            if not clear or self.elapsed>240:
                self.state='brake';self.elapsed=0.
                return [0,0,0]
            dx,dy=state.position[0]-self.bypass_start[0],state.position[1]-self.bypass_start[1]
            forward=dx*math.cos(self.bypass_heading)+dy*math.sin(self.bypass_heading)
            needed=self.cfg['obstacle_stop_distance']+self.cfg['body_size'][0]/2+.10
            if forward>=needed:
                self.state='brake';self.elapsed=0.
                return [0,0,0]
            return [.8,0,0]
        if self.state in ('evade','turn'):
            key=('left' if self.command[2]>0 else 'right') if self.command[2] else ('back' if self.command[0]<0 else ('turn_left' if self.command[1]>0 else 'turn_right'))
            if not self.cache.get(key) or self.elapsed>180:
                self.state='blocked';return [0,0,0]
            distance=math.dist(self.start,state.position[:2])
            required=self.cfg['body_size'][1]/2+self.cfg['stance_radius']+self.cfg['foot_pad_size'][1]/2+.10
            if clear and self.command[2] and distance>=required:
                self.state='bypass';self.bypass_start=state.position[:2]
                self.bypass_heading=state.rpy[2];self.elapsed=0.
                return [0,0,0]
            if clear and not self.command[2] and self.elapsed>.3:
                self.state='brake';self.elapsed=0.;return [0,0,0]
            return self.command
        return [0,0,0]
