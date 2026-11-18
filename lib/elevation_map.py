"""Temporal local elevation grid. Unknown cells are never assumed traversable."""
import math
import os
from depth_accelerator import np,extract
from statistics import median
from frames import depth_point,to_local,unrotate
from kinematics import LEGS,BASE_YAW,hip,rotate,rotate_rpy


def body_boxes(angles,ankles,rolls,suspensions,cfg):
    boxes=[]
    a,b,c=cfg['lengths']
    rod=c-cfg['tibia_tip_clearance']
    for leg in LEGS:
        yaw,p,k=angles[leg]
        theta=BASE_YAW[leg]+yaw
        hx,hy=hip(leg,cfg)
        knee_r=a+b*math.cos(p)
        origin=[hx+knee_r*math.cos(theta),hy+knee_r*math.sin(theta),-b*math.sin(p)]
        axis=[rotate_rpy(v,[0,p+k,theta]) for v in ([1,0,0],[0,1,0],[0,0,1])]
        for x,half in ((rod/2,[rod/2,.012,.012]),((rod+c)/2,[(c-rod)/2,.004,.004])):
            center=[origin[i]+x*axis[0][i] for i in range(3)]
            boxes.append((center,axis,half))
        boxes.append((origin,axis,[.018,.018,.018]))
        brace=[origin[i]+c*.5*axis[0][i]-.014*axis[1][i] for i in range(3)]
        boxes.append((brace,axis,[c*.325,.003,.0025]))
        foot=[origin[i]+(c+suspensions[leg])*axis[0][i] for i in range(3)]
        foot_axes=[rotate_rpy(v,[rolls[leg],p+k+ankles[leg],theta]) for v in ([1,0,0],[0,1,0],[0,0,1])]
        center=[foot[i]-.006*foot_axes[2][i] for i in range(3)]
        boxes.append((center,foot_axes,[.024,.015,.006]))
        boxes.append((foot,foot_axes,[cfg.get('ankle_shell_radius',.009)]*3))
    return boxes


def on_robot(point,boxes):
    for center,axes,half,extent in boxes:
        dx,dy,dz=point[0]-center[0],point[1]-center[1],point[2]-center[2]
        if abs(dx)>extent[0] or abs(dy)>extent[1] or abs(dz)>extent[2]:continue
        if all(abs(dx*ax[0]+dy*ax[1]+dz*ax[2])<=h+.0015 for ax,h in zip(axes,half)):
            return True
    return False


class ElevationMap:
    def __init__(self,cfg):
        self.cfg=cfg
        self.resolution=cfg['map_resolution']
        self.cells={}
        self.frames=0
        self.last_frame=0.
        self.self_returns=0
        self.last_samples=[]
        self.coverage={}
        self.stale_rejections=0
        self.frame_times={}
        self.rays={}
        self.accelerated=np is not None and cfg.get('depth_acceleration',True) and os.environ.get('SPIDER_DEPTH_ACCEL','1')!='0'

    def key(self,x,y):return round(x/self.resolution),round(y/self.resolution)

    def add(self,key,z,now):
        cell=self.cells.get(key)
        if cell is None:self.cells[key]=[z,.000002,now,1,None,0]
        elif abs(z-cell[0])>.015:
            if cell[4] is not None and abs(z-cell[4])<.004:cell[5]+=1
            else:cell[4],cell[5]=z,1
            if cell[5]>=2:self.cells[key]=[z,.000004,now,1,None,0]
        else:
            delta=z-cell[0]
            cell[0]+=.35*delta
            cell[1]=.65*cell[1]+.35*delta*delta
            cell[2],cell[3],cell[4],cell[5]=now,cell[3]+1,None,0

    def contact_patch(self,x,y,z,now):
        for dx in (-.01,0,.01):
            for dy in (-.01,0,.01):self.add(self.key(x+dx,y+dy),z,now)

    def ingest(self,image,position,rpy,now,boxes=(),frame_time=None,sensor='main',size=None,offset_x=0.):
        frame_time=now if frame_time is None else frame_time
        if now-frame_time>.096 or frame_time<=self.frame_times.get(sensor,-1.):
            self.stale_rejections+=1
            self.last_samples=[]
            return
        n=size or self.cfg['depth_size']
        grouped={}
        self.last_samples=[]
        ray_key=(n,self.cfg['depth_fov'])
        if ray_key not in self.rays:
            f=n/(2*math.tan(self.cfg['depth_fov']/2))
            self.rays[ray_key]=[-(i+.5-n/2)/f for i in range(n)]
        rays=self.rays[ray_key]
        mast=self.cfg['depth_mast_height']
        ax,ay,az=[rotate_rpy(v,rpy) for v in ([1,0,0],[0,1,0],[0,0,1])]
        px,py,pz=position
        boxes=[(c,a,h,[sum(abs(a[j][i])*(h[j]+.0015) for j in range(3)) for i in range(3)]) for c,a,h in boxes]
        buckets={}
        for box in boxes:
            center,_,_,extent=box
            for ix in range(math.floor((center[0]-extent[0])/.04),math.floor((center[0]+extent[0])/.04)+1):
                for iy in range(math.floor((center[1]-extent[1])/.04),math.floor((center[1]+extent[1])/.04)+1):
                    buckets.setdefault((ix,iy),[]).append(box)
        if self.accelerated:
            groups,self.last_samples,masked=extract(image,n,self.cfg['depth_fov'],mast,offset_x,position,(ax,ay,az),boxes,self.resolution)
            self.self_returns+=masked
            for ix,iy,z,lo,hi in groups:
                key=ix,iy
                if hi-lo>.008:self.cells[key]=[z,.001,now,0,z,0]
                else:self.add(key,z,now)
        else:
            for v in range(n):
                for u in range(n):
                    d=image[v*n+u]
                    if not math.isfinite(d) or not .04<d<.8:continue
                    p=[rays[v]*d+offset_x,rays[u]*d,mast-d]
                    if p[2]>-.04 or abs(p[0])>.55 or abs(p[1])>.50:continue
                    if on_robot(p,buckets.get((math.floor(p[0]/.04),math.floor(p[1]/.04)),())):
                        self.self_returns+=1
                        continue
                    if u%16==0 and v%16==0:self.last_samples.append(p)
                    x=px+ax[0]*p[0]+ay[0]*p[1]+az[0]*p[2]
                    y=py+ax[1]*p[0]+ay[1]*p[1]+az[1]*p[2]
                    z=pz+ax[2]*p[0]+ay[2]*p[1]+az[2]*p[2]
                    grouped.setdefault(self.key(x,y),[]).append(z)
            for key,values in grouped.items():
                if max(values)-min(values)>.008:
                    # Vertical faces/multiple surfaces are not a support height.
                    self.cells[key]=[median(values),.001,now,0,median(values),0]
                else:self.add(key,median(values),now)
        half=self.cfg['map_window']/2
        self.frames+=1
        if self.frames%8==0:
            self.cells={k:c for k,c in self.cells.items() if now-c[2]<self.cfg['map_max_age']
                        and abs(k[0]*self.resolution-position[0])<half and abs(k[1]*self.resolution-position[1])<half}
        self.last_frame=now
        self.frame_times[sensor]=frame_time

    def sample(self,x,y,now,radius=.014):
        kx,ky=self.key(x,y)
        # The centre cell is always the nearest valid sample when it qualifies.
        center=self.cells.get((kx,ky))
        if center and center[4] is None and now-center[2]<self.cfg['map_max_age']:return center
        choices=[]
        for dx in (-1,0,1):
            for dy in (-1,0,1):
                key=kx+dx,ky+dy
                c=self.cells.get(key)
                distance=math.hypot(key[0]*self.resolution-x,key[1]*self.resolution-y)
                if c and c[4] is None and now-c[2]<self.cfg['map_max_age'] and distance<radius:
                    choices.append((distance,c))
        if not choices:return None
        return min(choices,key=lambda p:p[0])[1]

    def patch(self,x,y,now,yaw=0.):
        values=[]
        # Full sole plus an explicit localization/tracking uncertainty margin.
        total=0
        hx=self.cfg['foot_pad_size'][0]/2+self.cfg.get('footprint_margin',.005)
        hy=self.cfg['foot_pad_size'][1]/2+self.cfg.get('footprint_margin',.005)
        for ix in range(9):
            for iy in range(7):
                dx,dy=(ix-4)*(hx/4),(iy-3)*(hy/3)
                total+=1
                xx,yy=rotate(dx,dy,yaw)
                sample=self.sample(x+xx,y+yy,now,.009)
                if sample:values.append((dx,dy,sample[0],sample[1]))
        if len(values)/total<.8:return None
        z=median(v[2] for v in values)
        spread=max(v[2] for v in values)-min(v[2] for v in values)
        if spread>.012 or max(v[3] for v in values)>.00006:return None
        dx=sum(v[0]*(v[2]-z) for v in values)/max(1e-9,sum(v[0]**2 for v in values))
        dy=sum(v[1]*(v[2]-z) for v in values)/max(1e-9,sum(v[1]**2 for v in values))
        nx,ny=rotate(-dx,-dy,yaw)
        length=math.sqrt(1+nx*nx+ny*ny)
        coverage=len(values)/total
        quality=coverage*max(0.,1-spread/.012)/length
        return {'height':z,'spread':spread,'coverage':coverage,'normal':[nx/length,ny/length,1/length],
                'area_m2':coverage*self.cfg['foot_pad_size'][0]*self.cfg['foot_pad_size'][1],'quality':quality}
