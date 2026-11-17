"""Verify full-resolution vectorized projection against the scalar pipeline."""
import json
import math
from pathlib import Path
import random
import sys
import time
from statistics import median

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from depth_accelerator import np,extract
from elevation_map import ElevationMap,body_boxes
from kinematics import LEGS,inverse,body_to_leg,neutral,rotate_rpy


def compare():
    if np is None:raise RuntimeError('NumPy unavailable; scalar fallback remains usable')
    cfg=json.loads((ROOT/'config.json').read_text())
    rng=random.Random(1212);n=cfg['depth_size']
    q={k:inverse(body_to_leg(neutral(k,cfg),k,cfg),cfg) for k in LEGS}
    boxes=body_boxes(q,{k:-sum(q[k][1:]) for k in LEGS},{k:0. for k in LEGS},{k:-.003 for k in LEGS},cfg)
    expanded=[(c,a,h,[sum(abs(a[j][i])*(h[j]+.0015) for j in range(3)) for i in range(3)]) for c,a,h in boxes]
    cases=[]
    for index in range(12):
        # Flat and tilted planes, noisy depths, discontinuities, invalid rays,
        # front/rear cameras, and real leg masks all retain every input pixel.
        pos=[.02,-.03,.117];rpy=[rng.uniform(-.25,.25),rng.uniform(-.25,.25),rng.uniform(-3,3)]
        image=[(.337 if index%2 else rng.uniform(.1,.7)) for _ in range(n*n)]
        if index%3==0:
            for i in range(0,len(image),7):image[i]=math.inf if i%2 else math.nan
        offset=(-.12 if index%3==1 else .12 if index%3==2 else 0.)
        grid=ElevationMap(dict(cfg,depth_acceleration=False));start=time.perf_counter()
        grid.ingest(image,pos,rpy,1.,boxes,offset_x=offset)
        scalar_s=time.perf_counter()-start
        axes=[rotate_rpy(v,rpy) for v in ([1,0,0],[0,1,0],[0,0,1])]
        start=time.perf_counter()
        groups,samples,masked=extract(image,n,cfg['depth_fov'],cfg['depth_mast_height'],offset,pos,axes,expanded,cfg['map_resolution'])
        fast=ElevationMap(cfg)
        for ix,iy,z,lo,hi in groups:
            if abs(ix*cfg['map_resolution']-pos[0])>=cfg['map_window']/2 or abs(iy*cfg['map_resolution']-pos[1])>=cfg['map_window']/2:continue
            if hi-lo>.008:fast.cells[ix,iy]=[z,.001,1.,0,z,0]
            else:fast.add((ix,iy),z,1.)
        vector_s=time.perf_counter()-start
        keys_equal=set(grid.cells)==set(fast.cells)
        error=max((abs(grid.cells[k][0]-fast.cells[k][0]) for k in grid.cells.keys()&fast.cells.keys()),default=0.)
        sample_error=max((math.dist(a,b) for a,b in zip(grid.last_samples,samples)),default=0.)
        passed=keys_equal and error<1e-12 and sample_error<1e-12 and grid.self_returns==masked and len(samples)==len(grid.last_samples)
        cases.append(dict(index=index,passed=passed,cells=len(grid.cells),masked=masked,max_height_difference_m=error,
            max_sample_difference_m=sample_error,scalar_ms=scalar_s*1000,vector_ms=vector_s*1000))
    return dict(passed=all(c['passed'] for c in cases),cases=cases,numpy_version=np.__version__,
        scalar_median_ms=median(c['scalar_ms'] for c in cases),vector_median_ms=median(c['vector_ms'] for c in cases))


if __name__=='__main__':
    result=compare();path=ROOT/'results'/'rc12-depth-benchmark.json'
    path.write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result,indent=2))
    sys.exit(0 if result['passed'] else 1)
