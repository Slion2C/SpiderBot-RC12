"""Isolated guided-load fixture; Supervisor is for this experiment only."""
import csv
import json
import math
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'lib'))
from controller import Supervisor
from kinematics import JOINTS,neutral,body_to_leg,inverse

r=Supervisor()
cfg=json.loads((ROOT/'config.json').read_text())
run=json.loads(r.getCustomData())
step=int(r.getBasicTimeStep())
motors=[r.getDevice('ML_'+j) for j in JOINTS]
sensors=[r.getDevice('ML_'+j+'_sensor') for j in JOINTS]
ankle=r.getDevice('ML_ankle_pitch')
slider=r.getDevice('ML_suspension_sensor')
contact=r.getDevice('ML_foot_contact')
for m,s in zip(motors,sensors):m.enableTorqueFeedback(step);s.enable(step)
slider.enable(step);contact.enable(step)
rows=[]
while r.step(step)!=-1:
    t=r.getTime()
    p=neutral('ML',cfg)
    if 3<t<9:p[2]+=.005*math.sin((t-3)*math.pi/3)
    q=inverse(body_to_leg(p,'ML',cfg),cfg)
    for m,v in zip(motors,q):m.setPosition(v)
    ankle.setPosition(-q[1]-q[2])
    row={'time':t,'body_z':r.getSelf().getPosition()[2],'suspension_m':slider.getValue(),
         'vertical_force_N':contact.getValues()[2],
         'contact':contact.getValues()[2]>.08,'max_torque_Nm':max(abs(m.getTorqueFeedback()) for m in motors),
         'max_error_deg':max(math.degrees(abs(s.getValue()-v)) for s,v in zip(sensors,q))}
    rows.append(row)
    if t>=12:
        measured=[x for x in rows if x['time']>2]
        lo,hi=cfg['suspension_limits']
        checks={'finite':all(math.isfinite(x['suspension_m']) for x in measured),
                'stroke_limits':all(lo-.0001<=x['suspension_m']<=hi+.0001 for x in measured),
                'contact_retained':all(x['contact'] for x in measured),
                'compressed_under_load':sum(x['suspension_m'] for x in measured)/len(measured)<-.0002,
                'no_mechanical_stop':all(lo+.0002<x['suspension_m']<hi-.0002 for x in measured),
                'no_overload':max(x['max_torque_Nm'] for x in measured)<=cfg['max_torque']+.01}
        average_force=sum(x['vertical_force_N'] for x in measured)/len(measured)
        expected=(run['load_kg']-cfg['foot_mass']+.002)*9.81
        checks['force_calibration_10percent']=abs(average_force-expected)/expected<.1
        result={'load_kg':run['load_kg'],'passed':all(checks.values()),'checks':checks,
                'suspension_range_m':[min(x['suspension_m'] for x in measured),max(x['suspension_m'] for x in measured)],
                'max_torque_Nm':max(x['max_torque_Nm'] for x in measured),
                'max_error_deg':max(x['max_error_deg'] for x in measured)}
        result.update(mean_vertical_force_N=average_force,expected_vertical_force_N=expected)
        out=Path(run['result_dir']);out.mkdir(parents=True,exist_ok=True)
        tag=f"single-leg-{run['load_kg']:.2f}kg"
        (out/(tag+'.json')).write_text(json.dumps(result,indent=2))
        with (out/(tag+'.csv')).open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        r.exportImage(str(out/(tag+'.png')),100)
        print(json.dumps(result),flush=True)
        r.simulationQuit(0)
        break
