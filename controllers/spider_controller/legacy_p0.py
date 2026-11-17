"""Physical motor controller; no Supervisor access or root pose writes."""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "lib"))
from controller import Robot
from kinematics import LEGS, JOINTS, rotate, body_to_leg, inverse, forward, hip, BASE_YAW
from statistics import median
from gait import Crawl
from navigation import Navigator, SENSORS
from terrain import TerrainCrawl
from state_estimator import StateEstimator

robot = Robot()
cfg = json.loads((ROOT / "config.json").read_text(encoding="utf-8"))
run = json.loads(robot.getCustomData() or "{}")
dt_ms = int(robot.getBasicTimeStep())
dt = dt_ms / 1000
terrain_mode=bool(run.get('terrain')) or str(run.get('scenario','')).startswith('terrain_')
gait = TerrainCrawl(cfg) if terrain_mode else Crawl(cfg)
depth_sensor=robot.getDevice('ground_depth')
depth_sensor.enable(64)
ankles={}
ankle_sensors={}
roll_sensors={}
suspension_sensors={}
for leg in LEGS:
    ankles[leg]=robot.getDevice(leg+'_ankle_pitch')
    ankles[leg].enableTorqueFeedback(dt_ms)
    ankle_sensors[leg]=robot.getDevice(leg+'_ankle_pitch_sensor')
    ankle_sensors[leg].enable(dt_ms)
    roll_sensors[leg]=robot.getDevice(leg+'_ankle_roll_sensor')
    roll_sensors[leg].enable(dt_ms)
    suspension_sensors[leg]=robot.getDevice(leg+'_suspension_sensor')
    suspension_sensors[leg].enable(dt_ms)
estimator=StateEstimator(cfg)
navigator = Navigator(cfg)
auto_mode = bool(run.get('auto')) or run.get('scenario')=='auto_nav'
range_sensors = {name:robot.getDevice('range_'+name) for name in SENSORS}
for sensor in range_sensors.values():sensor.enable(32)
camera = robot.getDevice('recon_camera')
camera.enable(cfg['camera_period_ms'])
led = robot.getDevice('status_led')
led.set(1)
previous_keys=set()
capture_count=0
camera_saved=False
demo_walk=bool(run.get('demo_walk'))
capture_dir=Path(run.get('result_dir',str(ROOT/'results'/'interactive')))
capture_dir.mkdir(parents=True,exist_ok=True)
motors, sensors = {}, {}
for leg in LEGS:
    for joint in JOINTS:
        name = f"{leg}_{joint}"
        motor = robot.getDevice(name)
        motor.setVelocity(cfg["max_velocity"])
        motor.enableTorqueFeedback(dt_ms)
        sensor = robot.getDevice(name + "_sensor")
        sensor.enable(dt_ms)
        motors[name], sensors[name] = motor, sensor
imu = robot.getDevice("imu")
imu.enable(dt_ms)
contacts = {leg:robot.getDevice(leg+"_foot_contact") for leg in LEGS}
for sensor in contacts.values():
    sensor.enable(dt_ms)
foot_offsets = {leg:0. for leg in LEGS}
receiver = robot.getDevice("command_receiver")
receiver.enable(dt_ms)
emitter = robot.getDevice("telemetry_emitter")
keyboard = robot.getKeyboard()
keyboard.enable(dt_ms)
command = [0., 0., 0.]
last_command = -100.
fault = ""
last_good = gait.update(0., [0,0])
tick = 0
print("HEX-24 ready. W/S move; A/D turn; Q/E strafe; M auto; N manual; Space stop; P photo. Click 3D view for focus.", flush=True)
while robot.step(dt_ms) != -1:
    now = robot.getTime()
    ranges={name:sensor.getValue() for name,sensor in range_sensors.items()}
    if run.get("scenario", "interactive") == "interactive":
        keys = []
        key = keyboard.getKey()
        while key != -1:
            keys.append(key & 0xffff)
            key = keyboard.getKey()
        pressed=set(keys)-previous_keys
        if ord('M') in pressed:
            auto_mode=True
            navigator=Navigator(cfg)
        if ord('N') in pressed:auto_mode=False
        command = [float(ord('W') in keys) - float(ord('S') in keys),
                   float(ord('A') in keys) - float(ord('D') in keys),
                   float(ord('Q') in keys) - float(ord('E') in keys)]
        if any(command):
            auto_mode=False
            demo_walk=False
        if ord(' ') in keys:
            auto_mode=False
            demo_walk=False
            command = [0.,0.,0.]
        if ord('P') in pressed and camera.getImage():
            capture_count+=1
            camera.saveImage(str(capture_dir/f'photo-{capture_count:03d}.png'),100)
        previous_keys=set(keys)
        if demo_walk:command=[1. if 2<now<218 else 0.,0.,0.]
    while receiver.getQueueLength():
        try:
            packet = json.loads(receiver.getString())
            values = packet["command"]
            if not isinstance(values,list) or len(values) not in (2,3):
                raise ValueError("Expected [forward, turn, optional strafe]")
            values = [float(v) for v in values]
            if not all(math.isfinite(v) for v in values):
                raise ValueError("Non-finite command")
            command = [max(-1.,min(1.,v)) for v in values]
            if len(command)==2:command.append(0.)
            last_command = now
        except (ValueError,KeyError,TypeError,OverflowError):
            command = [0.,0.,0.]
        receiver.nextPacket()
    if run.get("scenario", "interactive") != "interactive" and now-last_command > .3:
        command = [0.,0.,0.]
    if auto_mode and now>1.:
        command=navigator.update(dt,ranges)
    if run.get('scenario')=='auto_nav' and now>=run.get('duration',90)-4:
        auto_mode=False
        command=[0.,0.,0.]
    rpy = imu.getRollPitchYaw()
    estimator.update(now,dt,rpy,{leg:[sensors[f'{leg}_{j}'].getValue() for j in JOINTS] for leg in LEGS},
        {leg:s.getValue() for leg,s in ankle_sensors.items()}, {leg:s.getValue() for leg,s in roll_sensors.items()},
        {leg:s.getValue() for leg,s in suspension_sensors.items()},
        {leg:bool(s.getValue()) for leg,s in contacts.items()},gait.swing_legs)
    if now > 1. and max(abs(rpy[0]), abs(rpy[1])) > math.radians(30):
        fault = "tilt_limit"
    if fault:
        command = [0.,0.,0.]
    try:
        if terrain_mode and tick%8==0:
            pos,frame_rpy=estimator.pose_at(now)
            gait.observe(depth_sensor.getRangeImage(),{k:bool(s.getValue()) for k,s in contacts.items()},
                         pos[:2],pos[2],frame_rpy)
        elif terrain_mode:
            gait.contacts={k:bool(s.getValue()) for k,s in contacts.items()}
        targets = gait.update(dt, command)
        # Small contact-based touchdown trim; it moves physical feet through IK.
        # No body-pose feedback from the Supervisor is used.
        compensated = {}
        for leg, p in gait.feet.items():
            if terrain_mode and leg not in gait.swing_legs:
                if not contacts[leg].getValue():foot_offsets[leg]=min(.006,foot_offsets[leg]+.008*dt)
            elif not gait.active and not any(command):
                if not contacts[leg].getValue():
                    foot_offsets[leg] = min(.006, foot_offsets[leg]+.005*dt)
            else:
                foot_offsets[leg] = max(0.,foot_offsets[leg]-.004*dt)
            x,y = rotate(p[0]-gait.center[0],p[1]-gait.center[1],-gait.yaw)
            z=p[2]-(gait.body_z if terrain_mode else 0.)
            compensated[leg] = inverse(body_to_leg([x,y,z-foot_offsets[leg]],leg,cfg),cfg)
        targets = compensated
        last_good = targets
    except ValueError as exc:
        fault = f"kinematics: {exc}"
        command = [0.,0.,0.]
        targets = last_good
    for leg in LEGS:
        for joint, angle in zip(JOINTS, targets[leg]):
            motors[f"{leg}_{joint}"].setPosition(angle)
        # Active ankle pitch levels the sole; passive roll accommodates side slope.
        ankle_target=-targets[leg][1]-targets[leg][2]
        if terrain_mode:
            phi=BASE_YAW[leg]+targets[leg][0]
            ankle_target+=max(-.25,min(.25,-rpy[1]*math.cos(phi)+rpy[0]*math.sin(phi)))
        ankles[leg].setPosition(max(-2.9,min(1.3,ankle_target)))
    if tick % 5 == 0:
        image_data=camera.getImage()
        camera_ready=bool(image_data)
        led.set(3 if fault else (2 if auto_mode else 1))
        packet = {"time":now,"command":command,"phase":gait.phase,"rpy":rpy,"fault":fault,
                  "ranges":ranges,"mode":"auto" if auto_mode else "manual","navigation_state":navigator.state,
                  "avoidance_turns":navigator.turns,"camera_ready":camera_ready,
                  "terrain_mode":terrain_mode,"terrain_blocked":gait.blocked if terrain_mode else '',
                  "terrain_steps":gait.steps if terrain_mode else 0,"planned_body_z":gait.body_z if terrain_mode else cfg['stance_height']+cfg['foot_radius'],
                  "depth_frames":gait.depth.frames if terrain_mode else 0,
                  "estimated_position":estimator.position,"estimated_feet":estimator.feet,
                  "estimate_confident":estimator.confident,"estimated_velocity":estimator.velocity,
                  "suspensions":{k:s.getValue() for k,s in suspension_sensors.items()},
                  "ankles":{k:ankle_sensors[k].getValue() for k in LEGS},
                  "ankle_torques":{k:ankles[k].getTorqueFeedback() for k in LEGS},
                  "camera_dynamic_range":max(image_data[0::4])-min(image_data[0::4]) if image_data else 0,
                  "foot_contacts":{k:bool(s.getValue()) for k,s in contacts.items()},
                  "angles":{k:s.getValue() for k,s in sensors.items()},
                  "targets":{f"{leg}_{j}":q for leg in LEGS for j,q in zip(JOINTS,targets[leg])},
                  "torques":{k:m.getTorqueFeedback() for k,m in motors.items()}}
        emitter.send(json.dumps(packet).encode())
    if not camera_saved and run.get('duration') and now>=run['duration']-.5 and camera.getImage():
        camera.saveImage(str(capture_dir/f"{run.get('scenario')}-camera.png"),100)
        camera_saved=True
        if terrain_mode:
            (capture_dir/f"{run.get('scenario')}-depth.json").write_text(json.dumps({
                'samples':gait.depth.samples,'feet':gait.feet,'center':gait.center,'body_z':gait.body_z,
                'ranges':depth_sensor.getRangeImage()}),encoding='utf-8')
            depth_sensor.saveImage(str(capture_dir/f"{run.get('scenario')}-depth.png"),100)
    tick += 1
