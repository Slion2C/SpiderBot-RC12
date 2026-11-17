"""Rigid transforms: +X forward, +Y left, +Z up; R = Rz Ry Rx."""
import math
from kinematics import rotate_rpy,rotate,hip,BASE_YAW,forward


def unrotate(point,rpy):
    r,p,y=rpy
    x,v,z=point
    x,v=rotate(x,v,-y)
    x,z=math.cos(p)*x-math.sin(p)*z,math.sin(p)*x+math.cos(p)*z
    v,z=math.cos(r)*v+math.sin(r)*z,-math.sin(r)*v+math.cos(r)*z
    return [x,v,z]


def to_local(point,position,rpy):
    p=rotate_rpy(point,rpy)
    return [p[i]+position[i] for i in range(3)]


def to_body(point,position,rpy):
    return unrotate([point[i]-position[i] for i in range(3)],rpy)


def foot_body(leg,q,ankle,roll,suspension,cfg,sole=True):
    lengths=cfg['lengths'][:]
    lengths[2]+=suspension
    p=forward(q,lengths)
    if sole:
        tip=rotate_rpy([0,0,-cfg['foot_pad_size'][2]],[roll,q[1]+q[2]+ankle,0])
        dx,dy=rotate(tip[0],tip[1],q[0])
        p=[p[0]+dx,p[1]+dy,p[2]+tip[2]]
    x,y=rotate(p[0],p[1],BASE_YAW[leg])
    hx,hy=hip(leg,cfg)
    return [x+hx,y+hy,p[2]]


def mass_center(angles,ankles,rolls,suspensions,cfg):
    """Mass/geometry approximation, independent of the Supervisor COM."""
    body=cfg['body_size']
    boxes=[([0,0,0],math.prod(body)),([-.015,0,.033],.16*.11*.025),([.099,0,.04],.05*.075*.043)]
    volume=sum(v for _,v in boxes)
    points=[([sum(p[i]*v for p,v in boxes)/volume for i in range(3)],cfg['body_mass'])]
    a,b,c=cfg['lengths'];rod=c-cfg['tibia_tip_clearance']
    tibia_center=(rod*.024**2*rod/2+(c-rod)*.008**2*(c+rod)/2)/(rod*.024**2+(c-rod)*.008**2)
    for leg in angles:
        yaw,p,k=angles[leg];theta=BASE_YAW[leg]+yaw
        hx,hy=hip(leg,cfg)
        def link(radial,z):
            x,y=rotate(radial,0,theta)
            return [hx+x,hy+y,z]
        points.append((link(a/2,0),cfg['link_masses'][0]))
        points.append((link(a+b/2*math.cos(p),-b/2*math.sin(p)),cfg['link_masses'][1]))
        points.append((link(a+b*math.cos(p)+tibia_center*math.cos(p+k),-b*math.sin(p)-tibia_center*math.sin(p+k)),
                       cfg['link_masses'][2]-cfg['foot_mass']-cfg['ankle_carriage_mass']))
        ankle=foot_body(leg,angles[leg],ankles[leg],rolls[leg],suspensions[leg],cfg,False)
        sole=foot_body(leg,angles[leg],ankles[leg],rolls[leg],suspensions[leg],cfg)
        points.append((ankle,cfg['ankle_carriage_mass']+.002))
        points.append(([(ankle[i]+sole[i])/2 for i in range(3)],cfg['foot_mass']-.002))
    total=sum(m for _,m in points)
    return [sum(p[i]*m for p,m in points)/total for i in range(3)]


def depth_point(u,v,depth,size,fov,mast):
    f=size/(2*math.tan(fov/2))
    # Installation Ry(pi/2): image right is -body Y, image down -body X.
    return [-(v+.5-size/2)*depth/f,-(u+.5-size/2)*depth/f,mast-depth]


def convex_hull(points):
    p=sorted(set((x[0],x[1]) for x in points))
    def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    lower=[]
    for x in p:
        while len(lower)>1 and cross(lower[-2],lower[-1],x)<=0:lower.pop()
        lower.append(x)
    upper=[]
    for x in reversed(p):
        while len(upper)>1 and cross(upper[-2],upper[-1],x)<=0:upper.pop()
        upper.append(x)
    return lower[:-1]+upper[:-1]


def margin(points,center):
    hull=convex_hull(points)
    if len(hull)<3:return -1.
    return min(((b[0]-a[0])*(center[1]-a[1])-(b[1]-a[1])*(center[0]-a[0]))/
               math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(hull,hull[1:]+hull[:1]))
