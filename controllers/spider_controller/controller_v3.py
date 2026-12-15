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
from morph_controller import MorphController
from embedded_protocol import (FrameDecoder,pack_frame,camera_chunks,decode_velocity,decode_morph,
    decode_fault,decode_mission,MSG_TELEMETRY_SUMMARY,MSG_CAMERA_CHUNK,MSG_COMMAND_VEL,MSG_MORPH_REQ,
    MSG_FAULT_INJECT,MSG_MISSION_CTRL,MSG_HEARTBEAT)
from embedded_runtime import EmbeddedRuntime
from vision_beacon import detect_beacon,encode_png
from capstone_mission import CapstoneMission
from hunt_mission import HuntMission
import socket

def _angle_delta(a,b):
    d=a-b
    while d>math.pi:d-=2*math.pi
    while d<-math.pi:d+=2*math.pi
    return d

def _apply_leg_motors(mode,morph_cfg,cfg,motors):
    """Wheel sprint keeps the soft leg servo. Hex walking needs the faster one.

    The planner reads cfg['motor_acceleration']. The proto value stays the
    wheel value so a folded leg does not stiffen the chassis.
    """
    if mode=='WHEEL_ROVER':
        spec=morph_cfg.get('gait_overrides') or {}
        accel=float(spec.get('motor_acceleration',65))
        pid=[float(v) for v in spec.get('motor_pid',[28.,0.,.15])]
    else:
        spec=morph_cfg.get('walk_motor') or {}
        accel=float(spec.get('acceleration',120))
        pid=[float(v) for v in spec.get('pid',[52.,0.,.15])]
    cfg['motor_acceleration']=accel
    cfg['motor_pid']=pid
    for motor in motors.values():
        motor.setAcceleration(accel)
        motor.setControlPID(pid[0],pid[1],pid[2])


def _bound_drive(drive,cap,scale,cruise):
    """Copy a drive command. A list is normalized; MotionCommand is metres per second."""
    scale=float(scale)
    if isinstance(drive,MotionCommand):
        vx,vy,wz=drive.vx,drive.vy,drive.wz
        if cap is not None:
            vx=max(-cap,min(cap,vx))
            vy=max(-cap,min(cap,vy))
        vx*=scale;vy*=scale;wz*=scale
        return MotionCommand(vx,vy,wz,drive.target_height,drive.gait_hint,drive.stop_requested)
    values=[float(v) for v in (list(drive)+[0.,0.,0.])[:3]]
    if cap is not None and cruise>1e-6:
        limit=cap/cruise
        values[0]=max(-limit,min(limit,values[0]))
        values[2]=max(-limit,min(limit,values[2]))
    if scale<0.999:values=[v*scale for v in values]
    return values

def _elevation_preview(grid,position,yaw,now,n=12,span=0.9):
    rows=[]
    half=span/2.
    for iy in range(n):
        ly=half-span*(iy+.5)/n
        row=[]
        for ix in range(n):
            lx=-half+span*(ix+.5)/n
            wx=position[0]+math.cos(yaw)*lx-math.sin(yaw)*ly
            wy=position[1]+math.sin(yaw)*lx+math.cos(yaw)*ly
            sample=grid.sample(wx,wy,now)
            row.append(None if not sample else round(float(sample[0]),3))
        rows.append(row)
    return rows

def _local_relief(grid,state,now):
    foot_zs=[state.feet[k][2] for k in LEGS if state.contacts.get(k,False)]
    base_z=min(foot_zs) if foot_zs else 0.
    yaw=state.rpy[2]
    cy,sy=math.cos(yaw),math.sin(yaw)
    heights=list(foot_zs)
    for lx in (-0.34,-0.20,-0.06,0.08,0.22,0.35,0.46):
        for ly in (-0.24,-0.12,0.0,0.12,0.24):
            wx=state.position[0]+cy*lx-sy*ly
            wy=state.position[1]+sy*lx+cy*ly
            sample=grid.sample(wx,wy,now,0.025)
            if sample is not None:
                h=float(sample[0])
                # Ignore overhead tunnel lintels (>11 cm above stance soles);
                # walkable terrain steps and gaps sit within +/-11 cm.
                if -0.09<=h-base_z<=0.11:
                    heights.append(h)
    return (max(heights)-min(heights)) if len(heights)>=4 else 0.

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
# `uneven` keeps the contact estimator on stepped ground without forcing the
# terrain gait during the wheel sprint and the crawl.
estimator=StateEstimator(cfg,known_flat=not terrain and not run.get('uneven'))
motors={}
joint_sensors={}
ankles={}
ankle_sensors={}
roll_sensors={}
suspension_sensors={}
toe_sensors={}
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
    toe=robot.getDevice(leg+'_toe_sensor')
    if toe is not None:
        toe.enable(step)
        toe_sensors[leg]=toe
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
morph_active=False
morph=runtime=mission=link=decoder=gcs_addr=None
wheel_motors={}
wheel_sensors={}
mast_motor=mast_sensor=None
link_si=None
script_sent=None
script_vx=0.
script_wz=0.
beacon=None
prev_wheel=None
loco_held=False
leg_motor_profile=None
modes_seen=set()
manual_takeover=False
rx_count=0
tx_seq_telem=1
tx_seq_cam=1
queued_morph=None
queued_morph_until=0.
cam_id=1
last_mission_sig=None
camera_period=int(cfg['camera_period_ms'])
next_telem=0.
next_cam=.2
next_dump=.5
base_swing=cfg.get('flat_swing_height',.006)
last_gate={'tilt':0.,'contacts':6,'swinging':False,'speed':0.,'wheel_speed':0.,'feet':None,'com':None,'q':None,'beacon':None}
morph_names={}
try:
    for index in range(robot.getNumberOfDevices()):
        device=robot.getDeviceByIndex(index)
        if device is not None:morph_names[device.getName()]=device
except Exception:
    morph_names={}
_wheel_legs=('FL','FR','RL','RR')
if all(f'wheel_{n}' in morph_names and f'wheel_{n}_sensor' in morph_names for n in _wheel_legs) and 'mast_pitch' in morph_names and 'mast_pitch_sensor' in morph_names:
    morph_cfg=json.loads((ROOT/'config_morph.json').read_text(encoding='utf-8'))
    overrides=morph_cfg.get('gait_overrides') or {}
    if overrides:
        cfg.update(overrides)
        for motor in motors.values():motor.setVelocity(cfg['max_velocity'])
        periods=overrides.get('gait_periods')
        if isinstance(periods,dict):loco.scheduler.periods.update(periods)
        if 'terrain_handover_seconds' in overrides:loco.handover=float(overrides['terrain_handover_seconds'])
    morph=MorphController(cfg,morph_cfg)
    runtime=EmbeddedRuntime(morph_cfg)
    hunt_spec=dict(morph_cfg.get('hunt') or {})
    hunt_spec.setdefault('wheel_max_mps',float(morph_cfg['wheel_max_speed'])*float(morph_cfg['wheel_radius']))
    hunt_spec.setdefault('wheel_track',float(morph_cfg['wheel_track']))
    hunt_cam_ms=int(hunt_spec.get('camera_period_ms',64))
    mission=HuntMission(hunt_spec) if run.get('mission')=='hunt' else CapstoneMission()
    for name in _wheel_legs:
        wheel_motors[name]=morph_names[f'wheel_{name}']
        wheel_motors[name].setPosition(float('inf'))
        wheel_motors[name].setVelocity(0.)
        wheel_motors[name].enableTorqueFeedback(step)
        wheel_sensors[name]=morph_names[f'wheel_{name}_sensor']
        wheel_sensors[name].enable(step)
    mast_motor=morph_names['mast_pitch']
    mast_sensor=morph_names['mast_pitch_sensor']
    mast_sensor.enable(step)
    try:
        if run.get('link', True) is False:
            raise OSError('link disabled for this instance')
        host=morph_cfg['udp']['host']
        link=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        if hasattr(socket,'SIO_UDP_CONNRESET'):
            try:link.ioctl(socket.SIO_UDP_CONNRESET,False)
            except OSError:pass
        link.bind((host,int(morph_cfg['udp']['robot_port'])))
        link.setblocking(False)
        gcs_addr=(host,int(morph_cfg['udp']['gcs_port']))
        decoder=FrameDecoder()
    except OSError as exc:
        link=None
        print('Morph UDP disabled: %s'%exc,flush=True)
    morph_active=True
    print('Morph hardware online. V wheel, H hex, X crawl, G sentry, B wave, K capstone, L hunt.',flush=True)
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
auto_terrain_until=0.
auto_terrain_latched=False
tracking_stuck_s=0.
capture_dir=Path(run.get('result_dir',str(ROOT/'results'/'interactive')))
capture_dir.mkdir(parents=True,exist_ok=True)
print('HEX-24 v3 ready: W/S A/D Q/E; 1 tripod, 2 ripple, 3 wave, 0 adaptive; M auto, N manual, Space stop, R retry, P photo.',flush=True)
while robot.step(step)!=-1:
    now=robot.getTime()
    tick_start=time.perf_counter()
    manual_takeover=False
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
            if morph_active:morph.reset_sentry_aim()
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
        if morph_active:
            for key,mode_name in ((ord('V'),'WHEEL_ROVER'),(ord('H'),'HEXAPOD_WALK'),(ord('X'),'STEALTH_CRAWL'),
                                  (ord('G'),'SENTRY_GIMBAL'),(ord('B'),'WAVE_GREET')):
                if key in pressed:
                    manual_takeover=True
                    link_si=(0.,0.,0.)
                    if loco.recovery.state=='SAFE_STOP' and not fault:loco.reset_recovery(estimator if last_snapshot else None)
                    if morph.request(mode_name,last_gate):queued_morph=None
                    else:queued_morph=mode_name;queued_morph_until=now+5.0
            if ord('R') in pressed and not fault:
                loco.reset_recovery(estimator if last_snapshot else None)
            if any(command) or ord(' ') in keys:
                manual_takeover=True
                if any(command):queued_morph=None
            if ord('K') in pressed or ord('L') in pressed:
                queued_morph=None
                if mission.active:mission.abort()
                else:
                    link_si=None
                    if loco.recovery.state=='SAFE_STOP' and not fault:loco.reset_recovery(estimator if last_snapshot else None)
                    mission=HuntMission(hunt_spec) if ord('L') in pressed else CapstoneMission()
                    mission.start()
            elif manual_takeover and mission.active:mission.abort()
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
    if morph_active and link is not None:
        while True:
            try:packet_udp, _addr=link.recvfrom(16384)
            except BlockingIOError:break
            except OSError:break
            for msg_id, _seq, payload in decoder.feed(packet_udp):
                rx_count+=1
                runtime.feed(now)
                if msg_id==MSG_COMMAND_VEL and len(payload)>=12:
                    vel_cmd=decode_velocity(payload)
                    link_si=vel_cmd
                    if any(abs(v)>1e-6 for v in vel_cmd):
                        queued_morph=None
                        if mission.active:mission.abort()
                        if loco.recovery.state=='SAFE_STOP' and not fault:
                            loco.reset_recovery(estimator if last_snapshot else None)
                elif msg_id==MSG_MORPH_REQ:
                    mode_name=decode_morph(payload)
                    if mode_name:
                        if mission.active:mission.abort()
                        link_si=(0.,0.,0.)
                        if loco.recovery.state=='SAFE_STOP' and not fault:
                            loco.reset_recovery(estimator if last_snapshot else None)
                        if morph.request(mode_name,last_gate):queued_morph=None
                        else:queued_morph=mode_name;queued_morph_until=now+5.0
                elif msg_id==MSG_FAULT_INJECT and len(payload)>=2:
                    fault_name,enable=decode_fault(payload)
                    if fault_name:
                        runtime.inject(fault_name,enable)
                        if fault_name=='clear' or not enable:
                            if loco.recovery.state=='SAFE_STOP':
                                loco.reset_recovery(estimator if last_snapshot else None)
                elif msg_id==MSG_MISSION_CTRL:
                    action=decode_mission(payload)
                    if action in ('start','hunt'):
                        queued_morph=None
                        link_si=None
                        if loco.recovery.state=='SAFE_STOP' and not fault:
                            loco.reset_recovery(estimator if last_snapshot else None)
                        mission=HuntMission(hunt_spec) if action=='hunt' else CapstoneMission()
                        mission.start()
                    elif action in ('stop','estop'):
                        queued_morph=None
                        mission.abort()
                        morph.reset_sentry_aim()
                        if loco.recovery.state!='WALK' and not fault:
                            loco.reset_recovery(estimator if last_snapshot else None)
                        if action=='estop':link_si=(0.,0.,0.);command=[0.,0.,0.]
                elif msg_id==MSG_HEARTBEAT:pass
        if link_si is not None and runtime.watchdog_expired(now):link_si=None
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
    toes={k:s.getValue() for k,s in toe_sensors.items()}
    # R2025a's Python binding returns a C pointer; iteration is unbounded.
    forces={k:s.getValues()[:3] for k,s in contacts.items()}
    # Positive local Z carries the robot; -m*g is a hanging unloaded pad.
    loads={k:max(0.,v[2]) for k,v in forces.items()}
    lateral={k:math.hypot(v[0],v[1]) for k,v in forces.items()}
    raw={k:loads[k]>.08 and loads[k]>.3*lateral[k] for k in LEGS}
    dropout=run.get('contact_dropout')
    if dropout and dropout['start']<=now<=dropout['end']:raw[dropout['leg']]=False
    if morph_active and runtime.active('foot_sensor_dropout'):raw['FR']=False
    wall_contact={k:bool(walls[k].getValue()) or lateral[k]>max(.8,2*loads[k]) for k in LEGS}
    rpy=imu.getRollPitchYaw()
    state=estimator.update(now,dt,rpy,q,qa,qr,suspension,raw,loco.swing_legs,loco.ground_hint)
    if morph_active:
        wheel_now={name:sensor.getValue() for name,sensor in wheel_sensors.items()}
        if morph.mode=='WHEEL_ROVER' and morph.phase=='IDLE' and prev_wheel is not None:
            left=.5*(_angle_delta(wheel_now['FL'],prev_wheel['FL'])+_angle_delta(wheel_now['RL'],prev_wheel['RL']))/dt
            right=.5*(_angle_delta(wheel_now['FR'],prev_wheel['FR'])+_angle_delta(wheel_now['RR'],prev_wheel['RR']))/dt
            estimator.apply_wheel_odometry(now,dt,rpy,.5*(left+right)*morph.morph['wheel_radius'],morph.morph['wheel_body_z'])
        prev_wheel=wheel_now
    skip_depth=depth_disabled
    if morph_active and (abs(mast_sensor.getValue())>.05 or runtime.active('depth_blackout')):skip_depth=True
    if now+1e-8>=next_depth:
        pose,orientation=state.pose_at(next_depth)
        if state.confident and not skip_depth:
            timestamp=next_depth
            if run.get('stale_depth') and run['stale_depth'][0]<=now<=run['stale_depth'][1]:timestamp-=1.
            loco.grid.ingest(depth.getRangeImage(),pose,orientation,now,body_boxes(q,qa,qr,suspension,cfg),timestamp)
        next_depth+=.064
    else:loco.grid.last_samples=[]
    if (terrain or loco.terrain or run.get('uneven')) and cfg.get('aux_depth_enabled',True):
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
            if state.confident and not skip_depth:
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
    drive_command=command_si or command
    if morph_active:
        last_gate={'tilt':max(abs(rpy[0]),abs(rpy[1])),
                   'contacts':sum(1 for value in state.contacts.values() if value),
                   'swinging':bool(loco.swings),
                   'speed':math.hypot(state.velocity[0],state.velocity[1]),
                   'wheel_speed':max((abs(value) for value in morph.wheel_omega.values()),default=0.),
                   'feet':{leg:state.feet[leg][:] for leg in LEGS},
                   'com':state.com[:],'q':{leg:q[leg][:] for leg in LEGS},'beacon':beacon}
        if queued_morph:
            if now>queued_morph_until or fault:queued_morph=None
            elif morph.request(queued_morph,last_gate):queued_morph=None
        interactive=run.get('scenario','interactive')=='interactive'
        keys_drive=interactive and any(abs(float(value))>1e-6 for value in command)
        script=run.get('morph_script') or []
        script_now=None
        if script:
            due=[item for item in script if float(item.get('t',0))<=now]
            script_now=due[-1] if due else None
            if script_now and script_now.get('mode') and not fault:
                token=(float(script_now['t']),script_now['mode'])
                if script_sent!=token and morph.request(script_now['mode'],last_gate):script_sent=token
            if script_now and 'vx' in script_now:script_vx=float(script_now['vx'])
            if script_now and 'wz' in script_now:script_wz=float(script_now['wz'])
        mission_out=None
        if run.get('mission') in ('auto','hunt') and not mission.started and now>1 and last_gate['contacts']>=4 and not fault:
            mission.start()
        if mission.active and not fault:
            mission_out=mission.update(dt,state.position[0],morph.mode,morph.busy,
                                       bool(beacon and beacon.get('detected')),beacon=beacon,
                                       range_m=range_values.get('front'))
            if mission_out.get('morph') and not keys_drive:morph.request(mission_out['morph'],last_gate)
        sprint=bool(mission_out and mission_out.get('sprint'))
        if morph_active:
            override=float(hunt_spec.get('sprint_accel_rad_s2',90.0)) if sprint else None
            if override!=morph.wheel_accel_override:
                morph.wheel_accel_override=override
                accel=override if override is not None else float(morph.morph['wheel_accel'])
                for motor in wheel_motors.values():motor.setAcceleration(accel)
        mission_sig=(mission.kind,mission.phase)
        if mission_sig!=last_mission_sig:
            last_mission_sig=mission_sig
            if run.get('scenario','interactive')=='interactive' and not run.get('duration') and not run.get('timeline'):
                try:emitter.send(json.dumps({'mission_kind':mission.kind,'mission_phase':mission.phase}).encode())
                except Exception:pass
        si_vx=si_vy=si_wz=0.
        sourced=False
        cmd_source='IDLE'
        if fault:
            sourced=True
            cmd_source='FAULT'
        elif queued_morph:
            sourced=True
            cmd_source='MORPH_BRAKE'
        elif keys_drive and morph.mode=='WHEEL_ROVER':
            si_vx=float(command[0])*float(morph.morph['wheel_cruise'])
            si_wz=float(command[1])*float(morph.morph['wheel_yaw_rate'])
            sourced=True
            cmd_source='KEYBOARD'
        elif keys_drive and morph.mode=='SENTRY_GIMBAL':
            si_vx=float(command[0])*0.18
            si_vy=float(command[2])*0.10
            si_wz=float(command[1])*1.05
            sourced=True
            cmd_source='KEYBOARD'
        elif keys_drive:
            cmd_source='KEYBOARD'
        elif script:
            si_vx,si_wz=script_vx,script_wz
            sourced=True
            cmd_source='SCRIPT'
        elif mission_out and mission_out.get('active'):
            si_vx,si_wz=float(mission_out['vx']),float(mission_out['wz'])
            sourced=True
            cmd_source='MISSION'
        elif link_si is not None and not runtime.watchdog_expired(now) and not manual_takeover:
            si_vx,si_vy,si_wz=float(link_si[0]),float(link_si[1]),float(link_si[2])
            sourced=True
            cmd_source='GCS_UDP'
        elif link_si is not None and runtime.watchdog_expired(now):
            cmd_source='WATCHDOG'
        elif manual_takeover:
            cmd_source='TAKEOVER'
        morph.update(dt,si_vx,si_wz,last_gate,si_vy)
        if morph_active:
            profile='wheel' if (morph.mode=='WHEEL_ROVER' and morph.phase not in ('JACKING_UP','SETTLING')) else 'walk'
            if profile!=leg_motor_profile:
                _apply_leg_motors('WHEEL_ROVER' if profile=='wheel' else 'HEXAPOD_WALK',morph_cfg,cfg,motors)
                leg_motor_profile=profile
        if morph.reanchor_pending:
            estimator.reanchor_from_feet(rpy,q,qa,qr,suspension)
            loco.adopt_measured_feet(state.feet)
        loco.body.height_override=morph.height_override
        loco.body.vertical_rate=(0.075 if morph.phase in ('CRAWL_ENTER','CRAWL_EXIT')
                                 else (0.18 if morph.height_override is not None else None))
        loco.body.rpy_offset=morph.rpy_offset
        loco.body.xy_offset=morph.xy_offset
        if morph.mode=='STEALTH_CRAWL' or morph.phase=='CRAWL_ENTER':
            cfg['flat_swing_height']=min(base_swing,0.004)
        else:cfg['flat_swing_height']=base_swing
        if morph.gait_edge:loco.request_gait(morph.gait_edge)
        if mission_out and mission_out.get('terrain'):
            loco.terrain=True
            locked=mission_out.get('terrain_gait')
            if locked:loco.request_gait(str(locked))
            else:loco.manual_gait=False
        elif not (mission_out and mission_out.get('active')) and run.get('uneven') and morph.mode=='HEXAPOD_WALK' and not morph.busy:
            if _local_relief(loco.grid,state,now)>=0.009:
                auto_terrain_until=max(auto_terrain_until,now+2.5)
            if now<auto_terrain_until:
                loco.terrain=True
                if not auto_terrain_latched:
                    loco.request_gait('wave')
                    auto_terrain_latched=True
            else:
                loco.terrain=terrain
                if auto_terrain_latched:
                    loco.request_gait('tripod')
                    auto_terrain_latched=False
        else:
            loco.terrain=terrain
            auto_terrain_latched=False
            auto_terrain_until=0.
        if morph.freeze_velocity:drive_command=[0.,0.,0.]
        elif sourced:drive_command=MotionCommand(si_vx,si_vy,si_wz)
        elif keys_drive:drive_command=list(command)
        drive_command=_bound_drive(drive_command,None if morph.freeze_velocity else morph.speed_cap,runtime.speed_scale,cfg.get('cruise_speed',.08))
        modes_seen.add(morph.mode)
    try:
        if not fault:
            # Fold, jack, crawl and stationary sentry gimbal postures unload a corner foot by design.
            # A contact-loss probe during that window drives the foot into a step face and safe-stops.
            sentry_planted=morph_active and morph.mode=='SENTRY_GIMBAL' and sum(state.contacts.values())>=4
            if morph_active and (morph.busy or morph.joint_override or morph.reanchor_pending or sentry_planted) and loco.recovery.state!='SAFE_STOP':
                for leg in LEGS:loco.loss_times[leg]=0.
                loco.recovery.state='WALK'
                loco.recovery.reason=''
                loco.recovery.elapsed=0.
            holding=morph_active and morph.joint_override is not None and (morph.mode=='WHEEL_ROVER' or morph.busy or loco.recovery.state!='SAFE_STOP')
            if morph_active and loco_held and not holding:
                loco.feet={leg:state.feet[leg][:] for leg in LEGS}
                loco.swings.clear();loco.settling.clear();loco.ready=True
                for leg in LEGS:loco.loss_times[leg]=0.
                loco_held=False
            if morph_active and morph.phase=='JACKING_UP':
                # Measured XY from the wheel plant can sit inside the hip
                # exclusion. The jack then rolls the body back every frame.
                loco.feet=morph.jack_stance_feet(loco.body.position,loco.body.rpy)
                loco.swings.clear();loco.settling.clear();loco.failed_legs.clear();loco.ready=True
                state.reanchored.clear()
                for leg in LEGS:
                    loco.stance_heights[leg]=0.
                    loco.ground_heights[leg]=0.
                    loco.loss_times[leg]=0.
            if morph_active and morph.fr_override:loco.loss_times['FR']=0.
            if holding:
                for leg in LEGS:loco.loss_times[leg]=0.
                if morph.mode=='WHEEL_ROVER' and morph.phase=='IDLE':
                    loco.body.position[0]=state.position[0]
                    loco.body.position[1]=state.position[1]
                    loco.body.position[2]=state.position[2]
                    loco.body.rpy[2]=state.rpy[2]
                targets={leg:morph.joint_override[leg][:] for leg in LEGS}
                ankle_targets={leg:0. for leg in LEGS}
                applied=actuator.send(dt,targets,ankle_targets)
                loco_held=True
            else:
                if morph_active and (morph.busy or morph.mode=='SENTRY_GIMBAL') and morph.joint_override is None and not morph.fr_override and not loco.swings:
                    for leg in LEGS:
                        loco.feet[leg][2]=loco.stance_heights[leg]
                        loco.force_bias[leg]=0.
                targets,ankle_targets=loco.update(now,dt,drive_command,state,suspension,wall_contact,loads)
                if morph_active and loco.body.limited and not loco.swings and sum(state.contacts.values())>=4:
                    tracking_stuck_s+=dt
                    if tracking_stuck_s>=0.5:
                        loco.body.position[:2]=state.position[:2]
                        loco.body.rpy[2]=state.rpy[2]
                        loco.body.velocity=[0.,0.,0.]
                        loco.body.limited=''
                        tracking_stuck_s=0.
                else:tracking_stuck_s=0.
                # The update re-holds when the jack is still airborne or sentry leans on 4+ legs.
                if morph_active and (morph.busy or morph.reanchor_pending or sentry_planted) and loco.recovery.state!='SAFE_STOP':
                    loco.recovery.state='WALK'
                    loco.recovery.reason=''
                    loco.recovery.elapsed=0.
                    loco.probe_origin_z=None
                    loco.blocked=''
                if morph_active and morph.fr_override and loco.recovery.state!='SAFE_STOP':
                    targets={leg:values[:] for leg,values in targets.items()}
                    targets['FR']=list(morph.fr_override)
                    ankle_targets=dict(ankle_targets)
                    ankle_targets['FR']=0.
                    loco.loss_times['FR']=0.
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
    if morph_active:
        stopped=bool(fault) or (loco.recovery.state=='SAFE_STOP' and morph.mode!='WHEEL_ROVER' and not morph.busy)
        mast_motor.setPosition(0. if stopped else float(morph.mast_target))
        for name,motor in wheel_motors.items():
            motor.setVelocity(0. if stopped else float(morph.wheel_omega[name]))
    if pending_action and now>=1.0 and state.confident and sum(state.contacts.values())>=4:
        if loco.request_action(pending_action):action_started=True;pending_action=None
        elif now>3:pending_action=None
    hunt_camera=mission.kind=='hunt' and mission.active
    cam_ms=hunt_cam_ms if hunt_camera else int(cfg['camera_period_ms'])
    if cam_ms!=camera_period:
        camera.enable(cam_ms);camera_period=cam_ms
    if image_data is None or now-camera_last>=camera_period/1000.:
        fresh=camera.getImage()
        if fresh:
            image_data=fresh
            camera_range=max(fresh[0::4])-min(fresh[0::4])
            if morph_active:
                beacon=detect_beacon(fresh,camera.getWidth(),camera.getHeight())
        camera_last=now
    led.set(3 if fault or loco.recovery.state=='SAFE_STOP' else (2 if auto or (mission.kind=='hunt' and getattr(mission,'captured',False)) else 1))
    dq={leg:[(q[leg][i]-last_q[leg][i])/dt if last_q else 0. for i in range(3)] for leg in LEGS}
    last_q={k:v[:] for k,v in q.items()}
    support=[state.feet[k] for k in LEGS if state.contacts[k] and k not in loco.swings]
    support_margin=margin(support,state.com[:2])
    contact_confidence={k:(max(0.,1-state.residuals[k]/.012) if state.contacts[k] else 0.) for k in LEGS}
    snapshot=RobotState(now,dict(position=state.position,rpy=state.rpy),state.velocity,rpy,q,dq,state.feet,
        contact_confidence,{k:state.residuals[k]>=.012 for k in LEGS},support_margin,
        min(loco.map_coverage.values(),default=0.))
    need_supervisor_telem=not (run.get('scenario','interactive')=='interactive' and not run.get('duration') and not run.get('timeline'))
    message={}
    if need_supervisor_telem:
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
    if morph_active:
        pairs=[]
        thermal={}
        for leg in LEGS:
            for index,joint in enumerate(JOINTS):
                key=f'{leg}_{joint}'
                tau=motors[key].getTorqueFeedback()
                thermal[key]=tau
                pairs.append((tau,dq[leg][index]))
        for name,motor in wheel_motors.items():
            tau=motor.getTorqueFeedback()
            thermal['wheel_'+name]=tau
            pairs.append((tau,morph.wheel_omega[name]))
        runtime.note_cycle(time.perf_counter()-tick_start)
        runtime.update_power(dt,pairs)
        runtime.update_thermal(dt,thermal)
        embedded=runtime.snapshot()
        if need_supervisor_telem:
            message.update(morph_mode=morph.mode,morph_phase=morph.phase,morph_busy=morph.busy,
                           morph_reject=morph.reject_reason,wheel_omega=morph.wheel_omega,
                           beacon=beacon,mission_phase=mission.phase,mission_kind=mission.kind,
                           hunt={'captured':bool(getattr(mission,'captured',False)),
                                 'locked':bool(getattr(mission,'locked',False))},
                           target_range=(round(float(mission.range_m),3)
                                         if getattr(mission,'range_m',None) is not None else 0.0),
                           camera_period_ms=int(camera_period),embedded=embedded)
        if run.get('morph_script') or run.get('mission') in ('auto','hunt') or mission.started:
            if now>=next_dump:
                (capture_dir/'morph-status.json').write_text(json.dumps({
                    'time':now,'mode':morph.mode,'phase':morph.phase,'busy':morph.busy,
                    'modes_seen':sorted(modes_seen),'mission':mission.phase,'mission_kind':mission.kind,
                    'hunt':{'captured':bool(getattr(mission,'captured',False)),
                            'locked':bool(getattr(mission,'locked',False))},
                    'target_range':(round(float(mission.range_m),3)
                                    if getattr(mission,'range_m',None) is not None else None),
                    'camera_period_ms':int(camera_period),'toes':toes,'beacon':beacon,
                    'position':state.position,'reject':morph.reject_reason}),encoding='utf-8')
                next_dump=now+.5
    if need_supervisor_telem and not run.get('no_emitter'):
        emitter.send(json.dumps(message).encode())
    if morph_active and link is not None:
        try:
            if now>=next_telem:
                cmd_vec=([drive_command.vx,drive_command.vy,drive_command.wz]
                         if isinstance(drive_command,MotionCommand)
                         else [drive_command[0],drive_command[1],drive_command[2] if len(drive_command)>2 else 0.])
                telem={'t':round(now,3),'mode':morph.mode,'phase':morph.phase,'busy':morph.busy,
                       'mission':mission.phase,'mission_kind':mission.kind,
                       'hunt':{'captured':bool(getattr(mission,'captured',False)),
                               'locked':bool(getattr(mission,'locked',False))},
                       'target_range':(round(float(mission.range_m),3)
                                       if getattr(mission,'range_m',None) is not None else 0.0),
                       'camera_period_ms':int(camera_period),'toes':{k:round(v,4) for k,v in toes.items()},
                       'cmd_source':cmd_source,
                       'gait':loco.scheduler.mode,'terrain_active':bool(loco.terrain),
                       'sentry_state':morph.sentry_state,
                       'gimbal_rpy':[round(math.degrees(v),1) for v in morph.rpy_offset],
                       'cmd_vel':[round(float(v),3) for v in cmd_vec],
                       'recovery':loco.recovery.state,'reject':morph.reject_reason,'queued_morph':queued_morph,
                       'position':[round(v,3) for v in state.position],
                       'rpy':[round(v,3) for v in rpy],'velocity':[round(v,3) for v in state.velocity],
                       'contacts':{k:bool(state.contacts[k]) for k in LEGS},
                       'sensor_fault':sorted(loco.sensor_fault),
                       'beacon':beacon,'wheels':{k:round(v,3) for k,v in morph.wheel_omega.items()},
                       'forces':{k:[round(x,2) for x in forces[k]] for k in LEGS},
                       'torques':{k:round(motors[k].getTorqueFeedback(),3) for k in motors},
                       'embedded':runtime.snapshot(),'rx':rx_count,
                       'crc_failures':decoder.crc_failures,'dropped':decoder.dropped,'frames':decoder.frames,
                       'elevation':_elevation_preview(loco.grid,state.position,rpy[2],now)}
                payload=json.dumps(telem).encode()
                if len(payload)>8000:
                    telem.pop('elevation',None)
                    payload=json.dumps(telem).encode()
                link.sendto(pack_frame(MSG_TELEMETRY_SUMMARY,tx_seq_telem,payload),gcs_addr)
                tx_seq_telem=(tx_seq_telem+1)&0xFFFF
                next_telem=now+float(morph.morph.get('telemetry_period_s',.08))
            if image_data and now>=next_cam:
                blob=encode_png(image_data,camera.getWidth(),camera.getHeight())
                for piece in camera_chunks(cam_id,blob):
                    link.sendto(pack_frame(MSG_CAMERA_CHUNK,tx_seq_cam,piece),gcs_addr)
                    tx_seq_cam=(tx_seq_cam+1)&0xFFFF
                cam_id=(cam_id+1)&0xFFFF
                next_cam=now+float(morph.morph.get('camera_period_s',.2))
        except Exception:
            pass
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
