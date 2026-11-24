"""Run real Webots scenarios in fresh worlds, preserving raw CSV and console logs."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid
import math
import zipfile
import socket

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from build_model import build_proto, load_config, write_world

SCENARIOS = {"smoke":8,"stand":62,"forward":36,"backward":36,"left":36,"right":36,'strafe_left':36,'strafe_right':36,
             "stop":18,"endurance":186,"mass_plus20":36,"friction_05":36,
             "torque_060":36,"torque_120":36,"torque_180":36,"tilt_guard":6,'sensors':6,'auto_nav':90,
             'terrain_flat':26,'terrain_steps':220,'terrain_rubble':240,'terrain_gap':180}
SCENARIOS.update(terrain_flat=62,terrain_steps=500,terrain_rubble=500,terrain_deep_gap=300,speed60=36,ripple=36,wave=36,gait_switch=46,stop_phases=90,
                 fault_depth=48,terrain_rubble_23=240,terrain_rubble_41=240,terrain_rubble_67=240,terrain_rubble_101=240,
                 terrain_slope_up_5=180,terrain_slope_down_5=180,terrain_slope_up_10=180,terrain_slope_down_10=180)
SCENARIOS.update(terrain_course=1200,terrain_rubble_17=500,terrain_rubble_197=500,terrain_rubble_211=500)
SCENARIOS.update(gait_switch20=194,fault_stale_depth=24,fault_foot=24)
SCENARIOS.update(hop=8,crouch=5,stand_action=5,body_hop=8,airborne_jump_experimental=8,
                 terrain_step_up=150,terrain_step_down=150,terrain_gap_action=180,action_cycles=186,reverse=30)
for scenario in SCENARIOS:
    if scenario.startswith('terrain_rubble_') or scenario.startswith('terrain_slope_'):SCENARIOS[scenario]=500


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("scenarios",nargs="*",default=[k for k in SCENARIOS if k!="smoke"])
    parser.add_argument("--output",default="")
    parser.add_argument("--screenshot",action="store_true")
    parser.add_argument('--snapshots',nargs='*',type=int,default=[])
    parser.add_argument('--duration',type=float)
    parser.add_argument('--timeout',type=float,default=1800)
    parser.add_argument('--gait',choices=('tripod','ripple','wave'))
    parser.add_argument('--repeat',type=int,default=1)
    parser.add_argument('--si',action='store_true')
    parser.add_argument('--speed',type=float)
    parser.add_argument('--period',type=float)
    parser.add_argument('--torque',type=float)
    parser.add_argument('--action',choices=('stand','crouch','body_hop','step_up','step_down','gap_cross','recovery','airborne_jump_experimental'))
    args = parser.parse_args()
    if args.repeat<1:raise ValueError('repeat must be positive')
    result_dir = (Path(args.output) if args.output else ROOT/"results"/datetime.datetime.now().strftime("%Y%m%d-%H%M%S")).resolve()
    result_dir.mkdir(parents=True,exist_ok=True)
    cfg = load_config()
    build_proto(cfg)
    (result_dir/"config.json").write_text(json.dumps(cfg,indent=2),encoding="utf-8")
    source_files = sorted([*ROOT.glob('lib/*.py'),*ROOT.glob('tools/*.py'),*ROOT.glob('controllers/*/*.py'),
                           *ROOT.glob('tests/*.py'),*ROOT.glob('worlds/*.wbt'),ROOT/'config.json',ROOT/'protos'/'SpiderBot.proto'])
    source_files=[p for p in source_files if not p.name.startswith(('_','.'))]
    (result_dir/"source-sha256.json").write_text(json.dumps({str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                                                          for p in source_files},indent=2),encoding="utf-8")
    with zipfile.ZipFile(result_dir/'source-snapshot.zip','w',zipfile.ZIP_DEFLATED) as archive:
        for source in source_files:archive.write(source,str(source.relative_to(ROOT)))
    results = []
    for iteration,name in enumerate(args.scenarios*args.repeat):
        if name not in SCENARIOS:
            raise ValueError(name)
        scenario_dir=result_dir/(f'{iteration:02d}-{name}' if args.repeat>1 else '')
        scenario_dir.mkdir(parents=True,exist_ok=True)
        run = {"scenario":name,"duration":args.duration or SCENARIOS[name],"result_dir":str(scenario_dir),"screenshot":args.screenshot,
               'run_id':uuid.uuid4().hex}
        with socket.socket() as port_socket:
            port_socket.bind(('127.0.0.1',0))
            run['webots_port']=port_socket.getsockname()[1]
        if args.si:run['si_control']=True
        if args.gait:run['gait']=args.gait
        if args.speed is not None:
            if not math.isfinite(args.speed) or not 0<args.speed<=1.0:raise ValueError('speed range (0,1.0] m/s')
            run.update(cruise_speed=args.speed,ripple_speed=args.speed,wave_speed=args.speed)
        if args.period is not None:
            if args.gait is None:raise ValueError('--period requires --gait')
            run['gait_periods']=dict(cfg['gait_periods'],**{args.gait:args.period})
        if args.torque is not None:run['max_torque']=args.torque
        if args.action:run['action']=args.action
        if name in ('ripple','wave'):run['gait']=name
        if name=='speed60':run['cruise_speed']=.06
        if name=='fault_depth':run['depth_dropout']=[8,16];run['terrain']=True
        if name=='fault_stale_depth':run['stale_depth']=[8,12];run['terrain']=True
        if name=='fault_foot':run['contact_dropout']={'leg':'FL','start':8,'end':10};run['terrain']=True
        if name=='terrain_course':run.update(auto=True,mission_goal=[3.7,0.])
        if name in ('hop','crouch','body_hop','airborne_jump_experimental'):run['action']=name
        if name=='stand_action':run['action']='stand'
        if name=='terrain_step_up':run.update(terrain_kind='terrain_steps',action='step_up')
        if name=='terrain_step_down':
            run.update(terrain_kind='terrain_steps',action='step_down',initial_translation=[.65,0,.147])
        if name=='terrain_gap_action':run.update(terrain_kind='terrain_deep_gap',action='gap_cross')
        if name=='action_cycles':
            run['action_timeline']=[{'time':2+i*3.,'action':a} for i,a in enumerate(['crouch','stand','body_hop']*20)]
        if name=='reverse':run['timeline']=[{'time':0,'command':[0,0,0]},{'time':2,'command':[1,0,0]},
            {'time':12,'command':[-1,0,0]},{'time':25,'command':[0,0,0]}]
        if name=='gait_switch20':
            run['timeline']=[{'time':0,'command':[0,0,0]}]+[
                {'time':2+i*9,'command':[1 if (i//3)%2==0 else -1,0,0],'gait':('tripod','ripple','wave')[i%3]}
                for i in range(21)]+[{'time':190,'command':[0,0,0]}]
        if name=='stop_phases':
            timeline=[{'time':0,'command':[0,0,0]}]
            for i in range(20):
                start=2+i*4.3
                timeline.extend([{'time':start,'command':[1 if i%2==0 else -1,0,0]},
                                 {'time':start+1.05+(i%4)*.19,'command':[0,0,0]}])
            run['timeline']=timeline
        if name.startswith('terrain_slope_down_'):
            run['initial_translation']=[0,0,cfg['stance_height']+cfg['foot_radius']+math.sin(math.radians(int(name.rsplit('_',1)[-1])))]
        run['snapshots']=args.snapshots
        if name=="mass_plus20":run["mass_scale"]=1.2
        if name=="friction_05":run["friction"]=.5
        if name.startswith("torque_"):run["max_torque"]={"060":.6,"120":1.2,"180":1.8}[name.split('_')[1]]
        if name=="tilt_guard":
            run["initial_rotation"]=[1,0,0,1.57079632679]
            run["initial_translation"]=[0,0,.22]
        if name=='terrain_flat':run['required_progress']=.10
        if name=='terrain_gap':
            run['initial_translation']=[0,0,cfg['stance_height']+cfg['foot_radius']+.025]
            run['required_progress']=.75
        world = ROOT/'worlds'/f'_run_{run["run_id"]}.wbt'
        write_world(world,cfg,run)
        world_hash=hashlib.sha256(world.read_bytes()).hexdigest()
        (scenario_dir/f'{name}-run.json').write_text(json.dumps(dict(run,world_sha256=world_hash),indent=2),encoding='utf-8')
        (scenario_dir/f'{name}.wbt').write_bytes(world.read_bytes())
        command = [r"D:\Webots\msys64\mingw64\bin\webots.exe",f"--port={run['webots_port']}","--batch","--mode=fast","--minimize","--stdout","--stderr",str(world)]
        if not args.screenshot and not args.snapshots:command.insert(1,'--no-rendering')
        if args.screenshot or args.snapshots:
            command.remove("--minimize")
        print(f"Running {name}: {run['duration']} simulation seconds",flush=True)
        child=None
        try:
            with (scenario_dir/f'{name}.log').open('wb') as live_log:
                child=subprocess.Popen(command,cwd=ROOT,stdout=live_log,stderr=subprocess.STDOUT)
                child.wait(timeout=args.timeout)
            log=(scenario_dir/f'{name}.log').read_text(encoding='utf-8',errors='replace')
            path = scenario_dir/f"{name}.json"
            if path.exists():
                result = json.loads(path.read_text(encoding="utf-8"))
                if result.get('run_id')!=run['run_id']:raise RuntimeError('Stale result run ID')
                if child.returncode!=0:result.update(passed=False,exit_code=child.returncode)
            else:
                result = {"scenario":name,"passed":False,"error":"No supervisor result", "exit_code":child.returncode}
                print(log[-4000:],flush=True)
        except subprocess.TimeoutExpired as exc:
            subprocess.run(['taskkill','/PID',str(child.pid),'/T','/F'],capture_output=True)
            result = {"scenario":name,"passed":False,"error":"Timeout; owned Webots process tree terminated"}
        finally:
            world.unlink(missing_ok=True)
        results.append(result)
        (result_dir/"summary.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
        print(json.dumps(result,ensure_ascii=False),flush=True)
        if result.get("error")=="No supervisor result" and os.environ.get("SPIDER_NO_RETRY")!="1":
            # A missing supervisor result is a host hiccup, not a scenario verdict (seen
            # when several Webots instances run at once). Retry in side directories before
            # it aborts the rest of the batch; one retry proved too few on this host.
            attempts=int(os.environ.get("SPIDER_RETRIES","2"))
            env=dict(os.environ,SPIDER_NO_RETRY="1")
            for attempt in range(attempts):
                side=result_dir/f"retry{attempt+1}"
                subprocess.run([sys.executable,str(Path(__file__)),name,'--output',str(side)],cwd=ROOT,env=env)
                summary=side/"summary.json"
                if not summary.exists():continue
                retried=json.loads(summary.read_text())
                if retried and not retried[0].get("error"):
                    result=retried[0]
                    results[-1]=result
                    (result_dir/"summary.json").write_text(json.dumps(results,indent=2),encoding="utf-8")
                    print(json.dumps(result,ensure_ascii=False),flush=True)
                    break
        if result.get("error"):
            break
    print(f"Results: {result_dir}",flush=True)
    return 0 if all(r["passed"] for r in results) else 1


if __name__=="__main__":
    sys.exit(main())
