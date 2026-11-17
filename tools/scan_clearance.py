"""Sample approved sole targets and loaded suspension, not arbitrary joint poses."""
import itertools
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'lib'))
from body_controller import BodyController
from frames import to_local
from kinematics import LEGS,BASE_YAW,neutral,hip,rotate_rpy


def scan(cfg):
    body=BodyController(cfg)
    minimum=1.;worst=None;count=0;unreachable=0
    a,b,c=cfg['lengths'];rod=c-cfg['tibia_tip_clearance']
    # Foot-relative support surfaces are kept explicit for a 30 mm step.
    for leg,dx,dy,ground,compression,tilt in itertools.product(LEGS,(-.045,0.,.045),(-.015,0.,.015),
            (0.,.03),cfg['suspension_limits'],(-.08,0.,.08)):
        body.position=[0.,0.,cfg['stance_height']+cfg['foot_radius']+ground]
        body.rpy=[0.,tilt,0.]
        n=neutral(leg,cfg);sole=[n[0]+dx,n[1]+dy,ground]
        try:q,qa=body.solve({leg:sole},{leg:[0,0,1]},{leg:compression})
        except ValueError:unreachable+=1;continue
        yaw,p,k=q[leg];theta=BASE_YAW[leg]+yaw;hx,hy=hip(leg,cfg)
        knee=[hx+(a+b*math.cos(p))*math.cos(theta),hy+(a+b*math.cos(p))*math.sin(theta),-b*math.sin(p)]
        values=[]
        for lo,hi,width in ((0.,rod,.024),(rod,c,.008)):
            for x,y,z in itertools.product((lo,hi),(-width/2,width/2),(-width/2,width/2)):
                offset=rotate_rpy([x,y,z],[0,p+k,theta])
                world=to_local([knee[i]+offset[i] for i in range(3)],body.position,body.rpy)
                values.append(world[2]-ground)
        # Horizontal ankle shell relative to the commanded sole normal.
        values.append(cfg['foot_pad_size'][2]-cfg.get('ankle_shell_radius',.009))
        value=min(values);count+=1
        if value<minimum:
            minimum=value;worst=dict(leg=leg,dx=dx,dy=dy,ground=ground,compression=compression,pitch=tilt)
    return dict(sampled_targets=count,rejected_unreachable=unreachable,minimum_clearance_m=minimum,
                target_clearance_m=.003,passed=minimum>=.003,worst_case=worst,
                limitation='Local horizontal support/step surfaces; physical collision tests remain mandatory.')


if __name__=='__main__':
    cfg=json.loads((ROOT/'config.json').read_text())
    result=scan(cfg)
    path=ROOT/'results'/'rc12-clearance.json';path.parent.mkdir(exist_ok=True)
    path.write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2));sys.exit(0 if result['passed'] else 1)
