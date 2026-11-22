"""Normal Robot controller. Motor motion only; no world geometry access."""
import json
import math
import time
from dataclasses import asdict
import sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'lib'))
from controller import Robot
from kinematics import LEGS,JOINTS
from state_estimator import StateEstimator
from elevation_map import body_boxes
from locomotion import Locomotion
from actuator import Actuator
from speed_manager import MotionCommand
from motion_types import RobotState,ControlStatus
from frames import margin
from navigation import Navigator,SENSORS

robot=Robot()
cfg=json.loads((ROOT/'config.json').read_text(encoding='utf-8'))
run=json.loads(robot.getCustomData() or '{}')
if 'cruise_speed' in run:cfg['cruise_speed']=float(run['cruise_speed'])
for key in ('ripple_speed','wave_speed','gait_periods','motor_pid','motor_acceleration'):
    if key in run:cfg[key]=run[key]
if 'mission_goal' in run:cfg['mission_goal']=run['mission_goal']
step=int(robot.getBasicTimeStep())
dt=step/1000
terrain=bool(run.get('terrain')) or str(run.get('scenario','')).startswith('terrain_')
loco=Locomotion(cfg,terrain)
estimator=StateEstimator(cfg,known_flat=not terrain)
motors={}
joint_sensors={}
ankles={}
ankle_sensors={}
roll_sensors={}
suspension_sensors={}
contacts={}
walls={}
for leg in LEGS:
    for joint in JOINTS:
        key=f'{leg}_{joint}'
        motors[key]=robot.getDevice(key)
        motors[key].setVelocity(cfg['max_velocity'])
        motors[key].enableTorqueFeedback(step)
        joint_sensors[key]=robot.getDevice(key+'_sensor')
        joint_sensors[key].enable(step)
    ankles[leg]=robot.getDevice(leg+'_ankle_pitch')
    walls[leg]=robot.getDevice(leg+'_tibia_contact')
    walls[leg].enable(step)
    ankles[leg].enableTorqueFeedback(step)
    for dictionary,suffix in ((ankle_sensors,'_ankle_pitch_sensor'),(roll_sensors,'_ankle_roll_sensor'),
                              (suspension_sensors,'_suspension_sensor'),(contacts,'_foot_contact')):
        dictionary[leg]=robot.getDevice(leg+suffix)
        dictionary[leg].enable(step)
    if contacts[leg].getType()!=2:raise RuntimeError('Regenerate PROTO: foot sensor must be force-3d')
actuator=Actuator(cfg,motors,ankles)
imu=robot.getDevice('imu')
imu.enable(step)
depth=robot.getDevice('ground_depth')
depth.enable(64)
aux_depth={k:robot.getDevice('ground_depth_'+k) for k in ('front','rear')}
aux_active=False
coverage_low_since=None
coverage_good_since=None
next_aux=0.
aux_frames=0
camera=robot.getDevice('recon_camera')
camera.enable(cfg['camera_period_ms'])
ranges={k:robot.getDevice('range_'+k) for k in SENSORS}
for sensor in ranges.values():sensor.enable(32)
led=robot.getDevice('status_led')
receiver=robot.getDevice('command_receiver')
receiver.enable(step)
emitter=robot.getDevice('telemetry_emitter')
keyboard=robot.getKeyboard()
keyboard.enable(step)
auto=bool(run.get('auto')) or run.get('scenario')=='auto_nav'
demo=bool(run.get('demo_walk'))
action_started=False
pending_action=run.get('action')
last_action_id=None
last_q=None
last_snapshot=None
command_si=None
navigator=Navigator(cfg)
command=[0.,0.,0.]
last_command=-100.
previous=set()
fault=''
next_depth=.064
saved=False
photos=0
camera_last=-1.
camera_range=0
image_data=None
landing_events=[]
previous_reflexes={}
depth_disabled=False
save_requested=False
capture_dir=Path(run.get('result_dir',str(ROOT/'results'/'interactive')))
capture_dir.mkdir(parents=True,exist_ok=True)
print('HEX-24 v3 ready: W/S A/D Q/E; 1 tripod, 2 ripple, 3 wave, 0 adaptive; M auto, N manual, Space stop, R retry, P photo.',flush=True)
while robot.step(step)!=-1:
    now=robot.getTime()
    tick_start=time.perf_counter()
    if run.get('scenario','interactive')=='interactive':
        keys=set()
        key=keyboard.getKey()
        while key!=-1:
            keys.add(key&0xffff)
            key=keyboard.getKey()
        pressed=keys-previous
        command=[float(ord('W') in keys)-float(ord('S') in keys),
                 float(ord('A') in keys)-float(ord('D') in keys),
                 float(ord('Q') in keys)-float(ord('E') in keys)]
        if ord('M') in pressed:auto=True;navigator=Navigator(cfg)
        if ord('N') in pressed:auto=False;demo=False
        if any(command) or ord(' ') in keys:auto=False;demo=False
        if any(command) and loco.action.active:loco.action.cancel()
        if ord(' ') in keys:
            command=[0.,0.,0.];loco.action.cancel();command_si=None;pending_action=None
        for digit,mode in (('1','tripod'),('2','ripple'),('3','wave')):
            if ord(digit) in pressed:loco.request_gait(mode)
        if ord('0') in pressed:loco.manual_gait=False
        if ord('R') in pressed and not fault and sum(estimator.contacts.values())>=4:
            loco.request_action('recovery')
        if ord('P') in pressed and camera.getImage():
            photos+=1
            camera.saveImage(str(capture_dir/f'photo-{photos:03d}.png'),100)
        if ord('C') in pressed:pending_action='crouch'
        if ord('J') in pressed:pending_action='body_hop'
        if ord('T') in pressed:pending_action='stand'
        if ord('U') in pressed:pending_action='step_up'
        if ord('O') in pressed:pending_action='step_down'
        if demo:command=[1. if 2<now<498 else 0.,0.,0.]
        previous=keys
    while receiver.getQueueLength():
        try:
            packet=json.loads(receiver.getString())
            command_si=MotionCommand(**packet['motion']) if 'motion' in packet else None
            values=packet.get('command',[0.,0.,0.])
            if len(values) not in (2,3) or not all(math.isfinite(float(v)) for v in values):raise ValueError('command')
            command=[max(-1.,min(1.,float(v))) for v in values]
            if packet.get('stop_auto'):auto=False
            if len(command)==2:command.append(0.)
            if packet.get('gait'):loco.request_gait(packet['gait'])
            if packet.get('action') and packet.get('action_id')!=last_action_id:
                if packet['action'] not in loco.action.DURATIONS and packet['action'] not in loco.action.MISSIONS and packet['action']!='hop':raise ValueError('unknown_action')
                pending_action=packet['action'];last_action_id=packet.get('action_id')
            depth_disabled=bool(packet.get('depth_disabled',False))
            save_requested=save_requested or bool(packet.get('save',False))
            last_command=now
        except (ValueError,TypeError,KeyError,OverflowError):command=[0.,0.,0.];command_si=None;pending_action=None
        receiver.nextPacket()
    if run.get('scenario','interactive')!='interactive' and now-last_command>.3:command=[0.,0.,0.];command_si=None
    range_values={k:s.getValue() for k,s in ranges.items()}
    if auto and now>1:command=navigator.update(dt,range_values,estimator,loco)
    if run.get('scenario')=='auto_nav' and now>=run.get('duration',90)-4:
        auto=False
        command=[0.,0.,0.]
    q={leg:[joint_sensors[f'{leg}_{j}'].getValue() for j in JOINTS] for leg in LEGS}
    qa={k:s.getValue() for k,s in ankle_sensors.items()}
    qr={k:s.getValue() for k,s in roll_sensors.items()}
    suspension={k:s.getValue() for k,s in suspension_sensors.items()}
    # R2025a's Python binding returns a C pointer; iteration is unbounded.
    forces={k:s.getValues()[:3] for k,s in contacts.items()}
    # Positive local Z carries the robot; -m*g is a hanging unloaded pad.
    loads={k:max(0.,v[2]) for k,v in forces.items()}
    lateral={k:math.hypot(v[0],v[1]) for k,v in forces.items()}
    raw={k:loads[k]>.08 and loads[k]>.3*lateral[k] for k in LEGS}
    dropout=run.get('contact_dropout')
    if dropout and dropout['start']<=now<=dropout['end']:raw[dropout['leg']]=False
    wall_contact={k:bool(walls[k].getValue()) or lateral[k]>max(.8,2*loads[k]) for k in LEGS}
    rpy=imu.getRollPitchYaw()
    state=estimator.update(now,dt,rpy,q,qa,qr,suspension,raw,loco.swing_legs,loco.ground_hint)
    if now+1e-8>=next_depth:
        pose,orientation=state.pose_at(next_depth)
        if state.confident and not depth_disabled:
            timestamp=next_depth
            if run.get('stale_depth') and run['stale_depth'][0]<=now<=run['stale_depth'][1]:timestamp-=1.
            loco.grid.ingest(depth.getRangeImage(),pose,orientation,now,body_boxes(q,qa,qr,suspension,cfg),timestamp)
        next_depth+=.064
    else:loco.grid.last_samples=[]
    if terrain and cfg.get('aux_depth_enabled',True):
        low=len(loco.map_coverage)<6 or any(v<.8 for v in loco.map_coverage.values())
        if low:
            if coverage_low_since is None:coverage_low_since=now
            coverage_good_since=None
        else:
            coverage_low_since=None
            if coverage_good_since is None:coverage_good_since=now
        if not aux_active and coverage_low_since is not None and now-coverage_low_since>=.5:
            for sensor in aux_depth.values():sensor.enable(128)
            aux_active=True;next_aux=now+.128
        if aux_active and coverage_good_since is not None and now-coverage_good_since>10:
            for sensor in aux_depth.values():sensor.disable()
            aux_active=False
        if aux_active and now+1e-8>=next_aux:
            pose,orientation=state.pose_at(next_aux)
            timestamp=next_aux
            if run.get('stale_depth') and run['stale_depth'][0]<=now<=run['stale_depth'][1]:timestamp-=1.
            if state.confident and not depth_disabled:
                boxes=body_boxes(q,qa,qr,suspension,cfg)
                for label,sign in (('front',1),('rear',-1)):
                    loco.grid.ingest(aux_depth[label].getRangeImage(),pose,orientation,now,boxes,timestamp,
                                     label,cfg.get('aux_depth_size',96),sign*cfg.get('aux_depth_offset',.12))
                    aux_frames+=1
            next_aux+=.128
    if now>1 and max(abs(rpy[0]),abs(rpy[1]))>math.radians(30):fault='tilt_limit'
    if fault:command=[0.,0.,0.]
    if pending_action:command=[0.,0.,0.];command_si=None
    if run.get('action') in loco.action.MISSIONS and (loco.action.completed or loco.action.failure):command=[0.,0.,0.];command_si=None
    try:
        if not fault:
            targets,ankle_targets=loco.update(now,dt,command_si or command,state,suspension,wall_contact,loads)
            if loco.recovery.state=='SAFE_STOP':
                applied=actuator.previous or q
                targets=applied
            else:applied=actuator.send(dt,targets,ankle_targets)
        else:
            applied=actuator.previous or q
            targets=applied
    except ValueError as exc:
        fault='kinematics: '+str(exc)
        command=[0.,0.,0.]
        applied=actuator.previous or q
        targets=applied
    if pending_action and now>=1.0 and state.confident and sum(state.contacts.values())>=4:
        if loco.request_action(pending_action):action_started=True;pending_action=None
        elif now>3:pending_action=None
    if image_data is None or now-camera_last>=cfg['camera_period_ms']/1000.:
        fresh=camera.getImage()
        if fresh:
            image_data=fresh
            camera_range=max(fresh[0::4])-min(fresh[0::4])
        camera_last=now
    led.set(3 if fault or loco.recovery.state=='SAFE_STOP' else (2 if auto else 1))
    dq={leg:[(q[leg][i]-last_q[leg][i])/dt if last_q else 0. for i in range(3)] for leg in LEGS}
    last_q={k:v[:] for k,v in q.items()}
    support=[state.feet[k] for k in LEGS if state.contacts[k] and k not in loco.swings]
    support_margin=margin(support,state.com[:2])
    contact_confidence={k:(max(0.,1-state.residuals[k]/.012) if state.contacts[k] else 0.) for k in LEGS}
    snapshot=RobotState(now,dict(position=state.position,rpy=state.rpy),state.velocity,rpy,q,dq,state.feet,
        contact_confidence,{k:state.residuals[k]>=.012 for k in LEGS},support_margin,
        min(loco.map_coverage.values(),default=0.))
    saturated=any(abs(m.getTorqueFeedback())>=.98*run.get('max_torque',cfg['max_torque']) for m in motors.values())
    status=ControlStatus(loco.scheduler.mode,state.velocity,loco.speed_manager.status.get('reason','') or loco.body.limited,
        loco.action.telemetry(),loco.recovery.state,saturated,any(wall_contact.values()),fault or loco.recovery.reason)
    message={'time':now,'command':command,'phase':loco.phase,'fault':fault,'rpy':rpy,
        'ranges':range_values,'mode':'auto' if auto else 'manual','navigation_state':navigator.state,
        'avoidance_turns':navigator.turns,'camera_ready':bool(image_data),
        'camera_dynamic_range':camera_range,
        'terrain_mode':terrain,'terrain_blocked':loco.blocked,'terrain_steps':loco.steps,
        'planned_body_z':loco.body.position[2],'depth_frames':loco.grid.frames,
        'estimated_position':state.position,'estimated_feet':state.feet,'estimated_velocity':state.velocity,
        'estimate_confident':state.confident,'estimate_uncertainty':state.uncertainty,
        'desired_position':loco.body.position,'desired_rpy':loco.body.rpy,'reference_velocity':loco.body.velocity,
        'gait_mode':loco.scheduler.mode,'gait_switches':loco.scheduler.switches,
        'recovery_state':loco.recovery.state,'recovery_attempts':loco.recovery.attempts,
        'recovery_reason':loco.recovery.reason,
        'action':loco.action.telemetry(),'motion_command':asdict(command_si) if command_si else None,'gait_transition':loco.transition_target,'gait_period_s':loco.scheduler.period,'depth_accelerated':loco.grid.accelerated,
        'limit_reason':loco.body.limited,'contact_residuals':state.residuals,
        'support_wait':loco.wait_reason,
        'gate_usable':loco.gate_diag.get('usable',0),'gate_swing':loco.gate_diag.get('swing',0),
        'gate_no_contact':loco.gate_diag.get('no_contact',0),'gate_low_load':loco.gate_diag.get('low_load',0),
        'gate_high_residual':loco.gate_diag.get('high_residual',0),'gate_reason':loco.gate_diag.get('reason',''),
        'period_s':loco.timing['period'],'period_scale':loco.timing['period_scale'],
        'swing_duration_s':loco.timing['swing'],'settling_s':loco.timing['settling'],
        'due_delta_s':loco.timing['due_delta'],'half_cycle_s':loco.timing['half_cycle'],
        'map_coverage':loco.map_coverage,
        'stale_depth_rejections':loco.grid.stale_rejections,
        'anchor_repairs':sum(estimator.slip_repairs.values()),
        'aux_depth_active':aux_active,'aux_depth_frames':aux_frames,
        'depth_samples_body':loco.grid.last_samples,
        'planned_feet':loco.feet,'swing_legs':loco.swing_legs,
        'foot_forces':forces,'force_bias':loco.force_bias,
        'reflexes':{leg:s.reflex for leg,s in loco.swings.items()},
        'ankles':qa,'ankle_rolls':qr,'suspensions':suspension,
        'ankle_torques':{k:m.getTorqueFeedback() for k,m in ankles.items()},'foot_contacts':raw,
        'angles':{f'{leg}_{j}':v for leg in LEGS for j,v in zip(JOINTS,q[leg])},
        'targets':{f'{leg}_{j}':v for leg in LEGS for j,v in zip(JOINTS,applied[leg])},
        'raw_targets':{f'{leg}_{j}':v for leg in LEGS for j,v in zip(JOINTS,targets[leg])},
        'torques':{k:m.getTorqueFeedback() for k,m in motors.items()}}
    message.update(robot_state=asdict(snapshot),control_status=asdict(status),speed_status=loco.speed_manager.status,
                   suspension_stop=loco.suspension_stop,controller_wall_ms=(time.perf_counter()-tick_start)*1000)
    emitter.send(json.dumps(message).encode())
    for leg,check in loco.landing_checks.items():
        signature=(check['reflex'],check['contact'],check['wall'],check['safe'])
        if previous_reflexes.get(leg)!=signature:
            landing_events.append(dict(leg=leg,**check))
            previous_reflexes[leg]=signature
    if not saved and (save_requested or loco.recovery.state=='SAFE_STOP' or (run.get('duration') and now>=run['duration']-.5)):
        if image_data:camera.saveImage(str(capture_dir/f"{run.get('scenario')}-camera.png"),100)
        depth.saveImage(str(capture_dir/f"{run.get('scenario')}-depth.png"),100)
        (capture_dir/f"{run.get('scenario')}-map.json").write_text(json.dumps({
            'resolution':loco.grid.resolution,'cells':[[*k,*v[:4]] for k,v in loco.grid.cells.items()],
            'feet':loco.feet,'estimated_position':state.position,'body_reference':loco.body.position}),encoding='utf-8')
        (capture_dir/f"{run.get('scenario')}-landing-events.json").write_text(json.dumps(landing_events),encoding='utf-8')
        saved=True
