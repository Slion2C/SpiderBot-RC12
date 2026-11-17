"""Reproducible RC12 acceptance matrix. Each job owns its Webots process.

Unsafe traversal repetitions stop after the first failure; skipped repetitions
are explicitly reported as NOT RUN, never counted as successful trials.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]


def jobs(phase):
    if phase=='flat':
        for speed in (.04,.05,.06):
            for scenario in ('forward','backward','left','right','stop'):
                yield f'{scenario}-{speed:.2f}',[scenario,'--gait','tripod','--speed',str(speed)]+(['--duration','18'] if scenario in ('left','right') else []),1
        for scenario in ('stand','strafe_left','strafe_right','reverse','gait_switch20','stop_phases','endurance','sensors','auto_nav'):
            yield scenario,[scenario],1
    elif phase=='terrain':
        for gait in ('wave','ripple'):
            yield f'flat-{gait}',['terrain_flat','--gait',gait],1
        for scenario in ('terrain_steps','terrain_gap','terrain_deep_gap','terrain_slope_up_5','terrain_slope_down_5',
                         'terrain_slope_up_10','terrain_slope_down_10','terrain_rubble_17','terrain_rubble_23',
                         'terrain_rubble_41','terrain_rubble_67','terrain_rubble_101','terrain_course'):
            yield scenario,[scenario],1
    elif phase=='actions':
        yield 'action-cycles',['action_cycles'],1
        for scenario in ('terrain_step_up','terrain_step_down','terrain_gap_action'):
            yield scenario,[scenario],10
        yield 'airborne',['airborne_jump_experimental'],10
    elif phase=='robustness':
        for scenario in ('mass_plus20','friction_05','torque_060','torque_120','torque_180',
                         'fault_depth','fault_stale_depth','fault_foot','tilt_guard'):
            yield scenario,[scenario],1
        for torque in (.08,.12,.18):
            yield f'low-torque-{torque:.2f}',['forward','--torque',str(torque)],1


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('phases',nargs='*',default=['flat','terrain','actions','robustness'],choices=['flat','terrain','actions','robustness'])
    parser.add_argument('--output',default='results/rc12-acceptance')
    parser.add_argument('--resume',action='store_true')
    args=parser.parse_args()
    dest=(ROOT/args.output).resolve();dest.mkdir(parents=True,exist_ok=True)
    manifest=dest/'matrix.json'
    records=json.loads(manifest.read_text()) if args.resume and manifest.exists() else []
    for phase in args.phases:
        for name,options,repetitions in jobs(phase):
            key=f'{phase}/{name}'
            existing=next((x for x in records if x['job']==key),None)
            if args.resume and existing and existing.get('finished'):continue
            record=dict(job=key,requested_repetitions=repetitions,results=[],not_run=0,finished=False)
            if existing:records.remove(existing)
            records.append(record)
            for n in range(repetitions):
                output=dest/phase/name/str(n+1)
                command=[sys.executable,str(ROOT/'tools/run_tests.py'),*options,'--output',str(output),'--timeout','1800']
                start=time.monotonic()
                with (dest/'suite.log').open('a',encoding='utf-8') as log:
                    log.write('\n'+' '.join(command)+'\n');log.flush()
                    child=subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
                summary=output/'summary.json'
                result=json.loads(summary.read_text()) if summary.exists() else []
                passed=bool(result) and child.returncode==0 and all(r.get('passed') for r in result)
                record['results'].append(dict(iteration=n+1,passed=passed,returncode=child.returncode,
                    wall_seconds=time.monotonic()-start,summary=str(summary)))
                print(json.dumps(dict(job=key,iteration=n+1,passed=passed)),flush=True)
                manifest.write_text(json.dumps(records,indent=2),encoding='utf-8')
                unsafe=not result or any(not all(r.get('checks',{}).get(k,False) for k in ('no_controller_fault','no_body_ground_contact','no_tipping','joint_limits','no_self_collision')) for r in result)
                if not passed and repetitions>1 and unsafe:
                    # Retain the first failing seed/trajectory as evidence.
                    record['not_run']=repetitions-n-1
                    record['skip_reason']='Physical safety check failed; remaining repetitions are not validated.'
                    break
            record['finished']=True
            manifest.write_text(json.dumps(records,indent=2),encoding='utf-8')
    return 0 if all(r['not_run']==0 and all(x['passed'] for x in r['results']) for r in records) else 1


if __name__=='__main__':sys.exit(main())
