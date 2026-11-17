"""Optional vectorization of the unchanged full-resolution depth projection.

Only CPython 3.11 Windows wheels are bundled. Other runtimes use the scalar
path without changing the controller or requiring a network connection.
"""
from pathlib import Path
import sys

try:
    import numpy as np
except ImportError:
    if sys.platform=='win32' and sys.version_info[:2]==(3,11):
        sys.path.append(str(Path(__file__).resolve().parents[1]/'vendor'))
    try:import numpy as np
    except ImportError:np=None


def extract(image,n,fov,mast,offset_x,position,axes,boxes,resolution):
    """Return the scalar path's median/min/max groups, samples and mask count."""
    import math
    f=n/(2*math.tan(fov/2))
    raw=np.asarray(image,dtype=np.float64).reshape(n,n)
    valid=np.isfinite(raw)&(raw>.04)&(raw<.8)
    v,u=np.nonzero(valid);d=raw[v,u]
    x=-(v+.5-n/2)*d/f+offset_x
    y=-(u+.5-n/2)*d/f
    z=mast-d
    keep=(z<=-.04)&(np.abs(x)<=.55)&(np.abs(y)<=.50)
    x,y,z,u,v=(a[keep] for a in (x,y,z,u,v))
    self_mask=np.zeros(x.shape,dtype=bool)
    for c,a,h,extent in boxes:
        dx,dy,dz=x-c[0],y-c[1],z-c[2]
        candidate=(np.abs(dx)<=extent[0])&(np.abs(dy)<=extent[1])&(np.abs(dz)<=extent[2])
        indices=np.flatnonzero(candidate&~self_mask)
        if not indices.size:continue
        dx,dy,dz=dx[indices],dy[indices],dz[indices]
        inside=np.ones(indices.shape,dtype=bool)
        for axis,half in zip(a,h):inside&=np.abs(dx*axis[0]+dy*axis[1]+dz*axis[2])<=half+.0015
        self_mask[indices[inside]]=True
    masked=int(np.count_nonzero(self_mask))
    keep=~self_mask
    x,y,z,u,v=(a[keep] for a in (x,y,z,u,v))
    samples=np.column_stack((x,y,z))[(u%16==0)&(v%16==0)].tolist()
    ax,ay,az=axes;px,py,pz=position
    xx=px+ax[0]*x+ay[0]*y+az[0]*z
    yy=py+ax[1]*x+ay[1]*y+az[1]*z
    zz=pz+ax[2]*x+ay[2]*y+az[2]*z
    ix=np.rint(xx/resolution).astype(np.int64);iy=np.rint(yy/resolution).astype(np.int64)
    order=np.lexsort((zz,iy,ix));ix,iy,zz=(a[order] for a in (ix,iy,zz))
    if not len(zz):return [],samples,masked
    starts=np.r_[0,np.flatnonzero((ix[1:]!=ix[:-1])|(iy[1:]!=iy[:-1]))+1]
    ends=np.r_[starts[1:],len(zz)]
    lengths=ends-starts
    medians=(zz[starts+(lengths-1)//2]+zz[starts+lengths//2])/2
    groups=list(zip(ix[starts].tolist(),iy[starts].tolist(),medians.tolist(),zz[starts].tolist(),zz[ends-1].tolist()))
    return groups,samples,masked
