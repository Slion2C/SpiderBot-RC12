"""Static test-course specification. Used by builder/evaluator, not robot control."""
import random
from functools import lru_cache


@lru_cache(maxsize=32)
def terrain_blocks(kind):
    # (center_x, center_y, top_z, size_x, size_y); floor top is zero.
    if kind=='terrain_steps':
        return [(.65,0,.03,.55,1.0)]
    if kind.startswith('terrain_rubble'):
        seed=int(kind.rsplit('_',1)[-1]) if kind.rsplit('_',1)[-1].isdigit() else 17
        rng=random.Random(seed)
        return [(x,y,rng.uniform(.012,.028),.115,.105)
                for x in (.40,.53,.66,.79,.92,1.05) for y in (-.24,-.12,0,.12,.24)]
    if kind=='terrain_gap':
        # Raised approach and exit leave a real 40 mm wide, 25 mm deep groove.
        return [(-.35,0,.025,1.4,1.2),(.92,0,.025,1.06,1.2)]
    if kind=='terrain_deep_gap':
        return [(-.35,0,0.,1.4,1.2),(.92,0,0.,1.06,1.2)]
    if kind=='terrain_course':
        approaches=[(-.5,0,0.,5.,1.6),(3.04,0,0.,2.,1.6)]
        stones=[(x+.85,y,z,sx,sy) for x,y,z,sx,sy in terrain_blocks('terrain_rubble')]
        return approaches+terrain_blocks('terrain_steps')+stones
    return []


def ground_height(kind,x,y):
    z=-.15 if kind in ('terrain_deep_gap','terrain_course') else 0.
    for cx,cy,top,sx,sy in terrain_blocks(kind):
        if abs(x-cx)<=sx/2+1e-7 and abs(y-cy)<=sy/2+1e-7:z=max(z,top)
    return z


def on_terrain_surface(kind,p,tolerance=.004):
    x,y,z=p
    if abs(z-ground_height(kind,x,y))<=tolerance:return True
    for cx,cy,top,sx,sy in terrain_blocks(kind):
        if not -tolerance<=z<=top+tolerance:continue
        if abs(abs(x-cx)-sx/2)<=tolerance and abs(y-cy)<=sy/2+tolerance:return True
        if abs(abs(y-cy)-sy/2)<=tolerance and abs(x-cx)<=sx/2+tolerance:return True
    return False
