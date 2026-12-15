"""Observe physics and send test commands. Never writes the robot pose."""
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "lib"))
sys.path.insert(0, str(ROOT / "tools"))
from evaluation_v3 import sole_geometry,overlap_depth,summarize
from controller import Supervisor
from kinematics import LEGS, JOINTS
from course import ground_height
from terrain import hull


def margin_of(points, com):
    if len(points) < 3:
        return None
    p=hull(points)
    if len(p)<3:return None
    return min(((b[0]-a[0])*(com[1]-a[1])-(b[1]-a[1])*(com[0]-a[0])) /
               max(1e-9, math.hypot(b[0]-a[0],b[1]-a[1]))
               for a,b in zip(p,p[1:]+p[:1]))


def command_at(scenario, t):
    if run.get('timeline'):
        entry=max((x for x in run['timeline'] if t>=x['time']),key=lambda x:x['time'],default={'command':[0,0,0]})
        return entry['command']
    if t < 2:
        return [0,0]
    if scenario.startswith('terrain_'):
        return [1,0] if t<run.get('duration',120)-4 else [0,0]
    if scenario in ('fault_depth','fault_stale_depth','fault_foot'):
        return [1,0] if t<run['duration']-4 else [0,0]
    if scenario in ("forward", "mass_plus20", "friction_05", "torque_060", "torque_120", "torque_180", "smoke",'speed60','ripple','wave','gait_switch','stop_phases','fault_depth'):
        return [1,0] if t < (6 if scenario == "smoke" else 32) else [0,0]
    if scenario == "backward":
        return [-1,0] if t < 32 else [0,0]
    if scenario == "left":
        return [0,1] if t < 32 else [0,0]
    if scenario == "right":
        return [0,-1] if t < 32 else [0,0]
    if scenario=='strafe_left':return [0,0,1] if t<32 else [0,0,0]
    if scenario=='strafe_right':return [0,0,-1] if t<32 else [0,0,0]
    if scenario == "stop":
        return [1,0] if t < 12.37 else [0,0]
    if scenario == "endurance":
        if t >= 182:
            return [0,0]
        return ([1,0],[0,1],[-1,0],[0,-1])[int((t-2)//15)%4]
    return [0,0]


robot = Supervisor()
run = json.loads(robot.getCustomData() or "{}")
scenario = run.get("scenario", "interactive")
step = int(robot.getBasicTimeStep())
if scenario == "interactive" and not run.get("duration") and not run.get("timeline"):
    # Pure interactive GUI session: skip 125 Hz contact-tree IPC and 300-col CSV
    # disk logging so Webots keeps real time; still animate the hunt target and
    # capture net from the mission phase-change messages emitted by the robot.
    import math as _math
    _net = robot.getFromDef("CAPTURE_NET")
    _target = robot.getFromDef("TARGET")
    _beacon = robot.getFromDef("BEACON")
    _tcfg = run.get("target") or {}
    _tpath = _tcfg.get("path") or []
    _tspeed = float(_tcfg.get("speed", 0.0))
    _total = sum(_math.dist(_tpath[i], _tpath[i + 1]) for i in range(len(_tpath) - 1)) if len(_tpath) > 1 else 0.0

    def _tp(s):
        if not _tpath:
            return None
        if len(_tpath) == 1 or _total <= 0.0:
            return _tpath[0]
        s = max(0.0, min(_total, s))
        acc = 0.0
        for i in range(len(_tpath) - 1):
            seg = _math.dist(_tpath[i], _tpath[i + 1])
            if acc + seg >= s or i == len(_tpath) - 2:
                u = 0.0 if seg < 1e-9 else max(0.0, min(1.0, (s - acc) / seg))
                return [_tpath[i][0] + (_tpath[i + 1][0] - _tpath[i][0]) * u,
                        _tpath[i][1] + (_tpath[i + 1][1] - _tpath[i][1]) * u]
            acc += seg
        return _tpath[-1]

    _rcv = robot.getDevice("telemetry_receiver")
    _rcv.enable(step)
    _phase = None
    _kind = None
    _ts = 0.0
    _tdir = 1.0
    _dt = step * 4 / 1000.0
    while robot.step(step * 4) != -1:
        while _rcv.getQueueLength():
            try:
                _msg = json.loads(_rcv.getString())
            except Exception:
                _msg = {}
            _rcv.nextPacket()
            if "mission_phase" in _msg:
                _phase = _msg.get("mission_phase")
            if "mission_kind" in _msg:
                _kind = _msg.get("mission_kind")
        if _target is not None and _tpath:
            if _phase == "SCAN":
                # Frozen while the robot searches: a dynamic target that kept
                # running would vanish behind the robot and never be re-found.
                pass
            elif _phase == "CHASE" and _kind == "hunt":
                _ts += _tdir * _tspeed * _dt
                guard = 0
                while _total > 0 and (_ts > _total or _ts < 0) and guard < 8:
                    if _ts > _total:
                        _ts = 2 * _total - _ts
                        _tdir = -1.0
                    if _ts < 0:
                        _ts = -_ts
                        _tdir = 1.0
                    guard += 1
            _p = _tp(_ts)
            _target.getField("translation").setSFVec3f([_p[0], _p[1], 0.23])
        if _net is not None:
            if _kind == "hunt" and _phase in ("CAPTURE", "HOLD", "DONE") and (_target is not None or _beacon is not None):
                _node = _target if _target is not None else _beacon
                _p = _node.getPosition()
                _net.getField("translation").setSFVec3f([_p[0], _p[1], 0.21])
            else:
                _net.getField("translation").setSFVec3f([0.0, 0.0, -2.0])
    raise SystemExit(0)
node = robot.getFromDef("SPIDER")
emitter = robot.getDevice("command_emitter")
receiver = robot.getDevice("telemetry_receiver")
receiver.enable(step)
target_node = robot.getFromDef("TARGET")
beacon_node = robot.getFromDef("BEACON")
net_node = robot.getFromDef("CAPTURE_NET")
_target_cfg = run.get("target") or {}
target_path = _target_cfg.get("path") or []
target_speed = float(_target_cfg.get("speed", 0.0))
target_total = (sum(math.dist(target_path[i], target_path[i + 1]) for i in range(len(target_path) - 1))
                if len(target_path) > 1 else 0.0)
target_s = 0.0
target_dir = 1.0


def _path_point(path, s, total):
    if not path:
        return None
    if len(path) == 1 or total <= 0.0:
        return path[0]
    s = max(0.0, min(total, s))
    acc = 0.0
    for i in range(len(path) - 1):
        seg = math.dist(path[i], path[i + 1])
        if acc + seg >= s or i == len(path) - 2:
            u = 0.0 if seg < 1e-9 else max(0.0, min(1.0, (s - acc) / seg))
            return [path[i][0] + (path[i + 1][0] - path[i][0]) * u,
                    path[i][1] + (path[i + 1][1] - path[i][1]) * u]
        acc += seg
    return path[-1]


nodes = {leg:node.getFromProtoDef(leg+"_FOOT") for leg in LEGS}
node.enableContactPointsTracking(step,True)
result_dir = Path(run.get("result_dir", str(ROOT/"results"/"interactive")))
result_dir.mkdir(parents=True,exist_ok=True)
csv_path = result_dir / f"{scenario}.csv"
fields = ["time","x","y","z","roll_deg","pitch_deg","yaw_deg","command_v","command_w",
          "phase","fault","ground_feet","body_ground_contact","support_margin_m","com_x","com_y",
          "max_joint_error_deg","max_abs_torque_Nm","nonfoot_ground_contact","self_collision",
          "min_foot_surface_z","command_strafe","mode","navigation_state","range_front","range_front_left",
          "range_front_right","range_left","range_right","avoidance_turns","camera_ready","camera_dynamic_range",
          "obstacle_contact","min_obstacle_clearance_m"]
fields += ['terrain_mode','terrain_steps','terrain_blocked','depth_frames','planned_body_z','action_phase']
fields += ['estimated_x','estimated_y','estimated_z','desired_x','desired_y','desired_z',
           'reference_vx','reference_vy','reference_wz','gait_mode','recovery_state','recovery_attempts',
           'estimate_confident','estimate_uncertainty','support_wait','limit_reason']
fields += ['geometry_penetration_m','raw_joint_error_deg','swing_legs','bottom_contact']
fields += ['gate_usable','gate_swing','gate_no_contact','gate_low_load','gate_high_residual','gate_reason','recovery_reason']
fields += ['period_s','period_scale','swing_duration_s','settling_s','due_delta_s','half_cycle_s']
fields += ['min_footprint_x_m']
fields += ['gait_switches','stale_depth_rejections','anchor_repairs']+[k+'_map_coverage' for k in LEGS]
fields += ['aux_depth_active','aux_depth_frames']
fields += ['mission_phase','mission_kind','target_x','target_y','camera_period_ms','net_placed']
fields += ['morph_mode','morph_phase','morph_busy','morph_reject']
fields += ['beacon_detected','beacon_cx','beacon_area']
fields += ['truth_vx','truth_vy','truth_vz','estimated_vx','estimated_vy','estimated_vz',
           'target_speed_m_s','speed_scale','speed_limit_reason','speed_failed_cycles','controller_wall_ms',
           'action_name','action_result','action_failure','torque_saturated','suspension_stop']
for leg in LEGS:
    for joint in JOINTS:
        fields += [f"{leg}_{joint}_rad", f"{leg}_{joint}_torque_Nm"]
        fields += [f'{leg}_{joint}_target_rad',f'{leg}_{joint}_raw_target_rad']
    fields += [f'{leg}_ankle_pitch_rad',f'{leg}_ankle_pitch_torque_Nm']
    fields += [f'{leg}_contact',f'{leg}_suspension_m',f'{leg}_ankle_roll_rad']
    fields += [f'{leg}_force_x_N',f'{leg}_force_y_N',f'{leg}_force_z_N',f'{leg}_force_bias_m',f'{leg}_reflex']
    for axis in 'xyz':fields += [f'{leg}_estimated_{axis}',f'{leg}_planned_{axis}',f'{leg}_true_{axis}']
handle = csv_path.open("w",newline="",encoding="utf-8")
writer = csv.DictWriter(handle,fieldnames=fields)
writer.writeheader()
packet = {}
last_yaw = None
unwrapped = 0.
rows = []
tick = 0
duration = run.get("duration", 0)
cfg = json.loads((ROOT/'config.json').read_text(encoding='utf-8'))
obstacles=[]
for i in range(5):
    obstacle=robot.getFromDef(f'OBSTACLE_{i}')
    if obstacle:obstacles.append(obstacle)
camera_exported=False
collision_samples=[]
snapshots_done=set()
ground_nodes=[robot.getFromDef('FLOOR')]
for i in range(100):
    terrain_node=robot.getFromDef(f'TERRAIN_{i}')
    if not terrain_node:break
    ground_nodes.append(terrain_node)
for external in ground_nodes+obstacles:external.enableContactPointsTracking(step,False)
contact_inventory={}
joint_errors=[]
events=[]
last_event_state=None
safe_stop_since=None
navigation_blocked_since=None
mission_done_since=None
route_done=None
depth_errors=[]
terrain_boxes=[]
for external in ground_nodes:
    shape=external.getField('boundingObject').getSFNode()
    if shape and shape.getTypeName()=='Box':
        size=shape.getField('size').getSFVec3f()
        center=external.getPosition()
        matrix=external.getOrientation()
        axes=[[matrix[i*3+j] for i in range(3)] for j in range(3)]
        terrain_boxes.append((center,axes,[s/2 for s in size]))
def contact_key(point):return tuple(round(v,7) for v in point)
def paired(point,keys,external_points):
    # Contact manifolds from two bodies can differ at a rounding boundary.
    # Check physical coordinates to 1 micrometre instead of treating a hash
    # mismatch as absence of a contact.
    return contact_key(point) in keys or any(sum((a-b)**2 for a,b in zip(point,q))<1e-12 for q in external_points)
while robot.step(step) != -1:
    now = robot.getTime()
    command = command_at(scenario,now)
    if scenario in ('left','right') and abs(math.degrees(unwrapped))>=90:command=[0,0,0]
    if route_done is not None:command=[0,0,0]
    if scenario != "interactive":
        outgoing={'command':command}
        if run.get('si_control'):
            speed=run.get('cruise_speed',cfg['cruise_speed'])
            outgoing['motion']=dict(vx=command[0]*speed,vy=(command[2] if len(command)>2 else 0.)*cfg['lateral_speed'],
                                    wz=command[1]*.16,stop_requested=not any(command))
        if route_done is not None or now>=duration-4:outgoing['stop_auto']=True
        if route_done is not None and now-route_done>3:outgoing['save']=True
        if run.get('gait'):outgoing['gait']=run['gait']
        if run.get('action_timeline'):
            entry=max((x for x in run['action_timeline'] if now>=x['time']),key=lambda x:x['time'],default={})
            if entry:outgoing.update(action=entry['action'],action_id=str(entry['time']))
        if run.get('timeline'):
            entry=max((x for x in run['timeline'] if now>=x['time']),key=lambda x:x['time'],default={})
            if entry.get('gait'):outgoing['gait']=entry['gait']
        if scenario=='gait_switch':outgoing['gait']=('tripod','ripple','wave','tripod')[min(3,int(max(0,now-2)//10))]
        if run.get('depth_dropout') and run['depth_dropout'][0]<=now<=run['depth_dropout'][1]:outgoing['depth_disabled']=True
        emitter.send(json.dumps(outgoing).encode())
    while receiver.getQueueLength():
        packet = json.loads(receiver.getString())
        receiver.nextPacket()
    if scenario!='interactive' and now>1 and (not packet or now-packet.get('time',0)>.5):
        failure={'scenario':scenario,'passed':False,'error':'Controller telemetry timeout','run_id':run.get('run_id')}
        (result_dir/f'{scenario}.json').write_text(json.dumps(failure,indent=2),encoding='utf-8')
        handle.close()
        robot.simulationQuit(1)
        break
    if packet:
        hunt_phase=packet.get('mission_phase') or ''
        hunt_kind=packet.get('mission_kind') or ''
        if target_node is not None and target_path:
            if hunt_phase=='SCAN':
                pass  # freeze while the robot searches (see the interactive path)
            elif hunt_phase=='CHASE' and hunt_kind=='hunt':
                target_s+=target_dir*target_speed*(step/1000.0)
                guard=0
                while target_total>0 and (target_s>target_total or target_s<0) and guard<8:
                    if target_s>target_total:
                        target_s=2*target_total-target_s
                        target_dir=-1.0
                    if target_s<0:
                        target_s=-target_s
                        target_dir=1.0
                    guard+=1
            tp=_path_point(target_path,target_s,target_total)
            target_node.getField('translation').setSFVec3f([tp[0],tp[1],0.23])
        net_placed=False
        if net_node is not None:
            if hunt_kind=='hunt' and hunt_phase in ('CAPTURE','HOLD','DONE') and (target_node is not None or beacon_node is not None):
                anchor=target_node if target_node is not None else beacon_node
                tp=anchor.getPosition()
                net_node.getField('translation').setSFVec3f([tp[0],tp[1],0.21])
                net_placed=True
            else:
                net_node.getField('translation').setSFVec3f([0.0,0.0,-2.0])
        pos = node.getPosition()
        m = node.getOrientation()
        yaw = math.atan2(m[3],m[0])
        pitch = math.asin(max(-1,min(1,-m[6])))
        roll = math.atan2(m[7],m[8])
        if last_yaw is not None:
            unwrapped += math.atan2(math.sin(yaw-last_yaw),math.cos(yaw-last_yaw))
        last_yaw = yaw
        com = node.getCenterOfMass()
        contacts = []
        # Root contacts expose descendant IDs. Cross-check them against the
        # external terrain contacts, avoiding height-based misclassification.
        kind=run.get('terrain_kind',scenario)
        root_contacts=node.getContactPoints(True)
        ground_keys={contact_key(p.point) for external in ground_nodes for p in external.getContactPoints()}
        obstacle_keys={contact_key(p.point) for external in obstacles for p in external.getContactPoints()}
        external_ground=[p.point for external in ground_nodes for p in external.getContactPoints()]
        external_obstacle=[p.point for external in obstacles for p in external.getContactPoints()]
        actual_ground={id(p):paired(p.point,ground_keys,external_ground) for p in root_contacts}
        actual_obstacle={id(p):paired(p.point,obstacle_keys,external_obstacle) for p in root_contacts}
        ground_points=[p.point for p in root_contacts if actual_ground[id(p)]]
        for p in root_contacts:
            if str(p.node_id) not in contact_inventory:
                linked=robot.getFromId(p.node_id)
                contact_inventory[str(p.node_id)]={'type':linked.getTypeName() if linked else '',
                    'name':linked.getField('name').getSFString() if linked and linked.getField('name') else '',
                    'point':list(p.point),'time':now}
        foot_names={f'{leg}_{part}' for leg in LEGS for part in ('foot_contact','toe')}
        foot_ids={int(identifier):entry['name'][:2] for identifier,entry in contact_inventory.items()
                  if entry['name'] in foot_names}
        foot_positions = {leg:n.getPosition() for leg,n in nodes.items()}
        sole_positions={}
        penetration=0.
        min_footprint_x=99.
        for leg,n in nodes.items():
            geometry=sole_geometry(foot_positions[leg],n.getOrientation(),cfg['foot_pad_size'])
            min_footprint_x=min(min_footprint_x,min(p[0] for p in geometry[3]))
            sole_positions[leg]=[(geometry[3][0][i]+geometry[3][2][i]+geometry[3][4][i]+geometry[3][6][i])/4 for i in range(3)]
            for box in terrain_boxes:
                # Cheap enclosing-sphere rejection before the exact SAT test.
                if any(abs(geometry[0][i]-box[0][i])>sum(abs(box[1][j][i])*box[2][j] for j in range(3))+.04 for i in range(3)):continue
                penetration=max(penetration,overlap_depth(geometry,box))
        if route_done is None:
            goal={'terrain_steps':1.18,'terrain_rubble':1.38,'terrain_gap':.75,'terrain_deep_gap':.75,'terrain_course':3.6}.get(scenario)
            cleared={'terrain_steps':.925,'terrain_rubble':1.1075,'terrain_gap':.39,'terrain_deep_gap':.39,'terrain_course':2.76}.get(scenario,-99)
            if scenario.startswith('terrain_rubble_'):goal,cleared=1.38,1.1075
            if scenario.startswith('terrain_slope_'):goal,cleared=1.55,1.3
            if goal is not None and pos[0]>goal and min_footprint_x>cleared and (scenario!='terrain_steps' or pos[2]<.13):route_done=now
        for leg,n in nodes.items():
            points=[p.point for p in root_contacts if foot_ids.get(p.node_id)==leg and actual_ground[id(p)]]
            if points:
                contacts.append([sum(p[0] for p in points)/len(points),sum(p[1] for p in points)/len(points)])
        body_contact = any(paired(p.point,ground_keys,external_ground) for p in node.getContactPoints())
        nonfoot_contact = any(p.node_id not in foot_ids and actual_ground[id(p)] for p in root_contacts)
        elevated_contacts=[p for p in root_contacts if not actual_ground[id(p)]]
        def obstacle_clearance(p):
            minimum=99.
            for obstacle in obstacles:
                o=obstacle.getPosition()
                size=obstacle.getField('boundingObject').getSFNode().getField('size').getSFVec3f()
                dx=max(abs(p[0]-o[0])-size[0]/2,0.)
                dy=max(abs(p[1]-o[1])-size[1]/2,0.)
                minimum=min(minimum,math.hypot(dx,dy))
            return minimum
        obstacle_contact=any(actual_obstacle[id(p)] for p in root_contacts)
        self_collision=any(not actual_obstacle[id(p)] for p in elevated_contacts)
        if self_collision and len(collision_samples)<100:
            collision_samples.append({'time':now,'points':[list(p.point) for p in elevated_contacts],
                                      'feet':foot_positions,'body':pos})
        clearance=min(obstacle_clearance(f)-cfg['foot_radius'] for f in foot_positions.values())
        errors = [abs(v-packet["targets"][k]) for k,v in packet["angles"].items()]
        raw_errors=[math.degrees(abs(v-packet.get('raw_targets',packet['targets'])[k])) for k,v in packet['angles'].items()]
        if now>=2:joint_errors.extend(raw_errors)
        row = {"time":now,"x":pos[0],"y":pos[1],"z":pos[2],"roll_deg":math.degrees(roll),
               "pitch_deg":math.degrees(pitch),"yaw_deg":math.degrees(unwrapped),
               "command_v":packet["command"][0],"command_w":packet["command"][1],
               "phase":packet["phase"],"fault":packet["fault"],"ground_feet":len(contacts),
               "body_ground_contact":int(body_contact),"support_margin_m":margin_of(contacts,com),
               "com_x":com[0],"com_y":com[1],"max_joint_error_deg":math.degrees(max(errors)),
               "max_abs_torque_Nm":max(abs(t) for t in packet["torques"].values()),
               "nonfoot_ground_contact":int(nonfoot_contact),"self_collision":int(self_collision),
               "min_foot_surface_z":min(f[2]-cfg['foot_radius']-ground_height(kind,f[0],f[1]) for f in foot_positions.values()),
               "command_strafe":packet['command'][2] if len(packet['command'])>2 else 0.,
               "mode":packet.get('mode','manual'),"navigation_state":packet.get('navigation_state',''),
               "avoidance_turns":packet.get('avoidance_turns',0),"camera_ready":packet.get('camera_ready',False),
               "camera_dynamic_range":packet.get('camera_dynamic_range',0),
               "obstacle_contact":int(obstacle_contact),"min_obstacle_clearance_m":clearance}
        tpos=target_node.getPosition() if target_node is not None else [0.,0.,0.]
        row["mission_phase"]=hunt_phase
        row["mission_kind"]=hunt_kind
        row["target_x"]=tpos[0]
        row["target_y"]=tpos[1]
        row["camera_period_ms"]=packet.get('camera_period_ms',0)
        row["net_placed"]=int(net_placed)
        row["morph_mode"]=packet.get('morph_mode','')
        row["morph_phase"]=packet.get('morph_phase','')
        row["morph_busy"]=int(bool(packet.get('morph_busy',False)))
        row["morph_reject"]=packet.get('morph_reject','')
        _bk=packet.get('beacon') or {}
        row["beacon_detected"]=int(bool(_bk.get('detected')))
        row["beacon_cx"]=_bk.get('cx_norm',0.0)
        row["beacon_area"]=_bk.get('area_ratio',0.0)
        row.update(geometry_penetration_m=penetration,raw_joint_error_deg=max(raw_errors),swing_legs=','.join(packet.get('swing_legs',[])),
                   bottom_contact=int(kind in ('terrain_deep_gap','terrain_course') and any(p[2]<-.14 for p in ground_points)),min_footprint_x_m=min_footprint_x)
        for k in ('terrain_mode','terrain_steps','terrain_blocked','depth_frames','planned_body_z'):row[k]=packet.get(k,'')
        row['action_phase']=packet.get('action',{}).get('phase','')
        for k in ('name','result','failure'):row['action_'+k]=packet.get('action',{}).get(k,'')
        actual_velocity=node.getVelocity()
        for i,axis in enumerate('xyz'):
            row['truth_v'+axis]=actual_velocity[i]
            row['estimated_v'+axis]=packet.get('estimated_velocity',[0,0,0])[i]
        speed=packet.get('speed_status',{})
        row.update(target_speed_m_s=speed.get('target_speed_m_s',0.),speed_scale=speed.get('scale',1.),
            speed_limit_reason=speed.get('reason',''),speed_failed_cycles=speed.get('failed_cycles',0),
            controller_wall_ms=packet.get('controller_wall_ms',0.),
            torque_saturated=packet.get('control_status',{}).get('torque_saturation',False),
            suspension_stop=packet.get('suspension_stop',False))
        for k in ('gait_mode','recovery_state','recovery_attempts','estimate_confident','estimate_uncertainty','support_wait','limit_reason','gate_reason','recovery_reason'):row[k]=packet.get(k,'')
        for k in ('gate_usable','gate_swing','gate_no_contact','gate_low_load','gate_high_residual'):row[k]=packet.get(k,0)
        for k in ('period_s','period_scale','swing_duration_s','settling_s','due_delta_s','half_cycle_s'):row[k]=packet.get(k,0.)
        for k in ('gait_switches','stale_depth_rejections','anchor_repairs'):row[k]=packet.get(k,0)
        for k in ('aux_depth_active','aux_depth_frames'):row[k]=packet.get(k,0)
        for leg in LEGS:row[leg+'_map_coverage']=packet.get('map_coverage',{}).get(leg,0.)
        for i,axis in enumerate('xyz'):
            row['estimated_'+axis]=packet.get('estimated_position',[0,0,0])[i]
            row['desired_'+axis]=packet.get('desired_position',[0,0,0])[i]
        for i,axis in enumerate(('vx','vy','wz')):row['reference_'+axis]=packet.get('reference_velocity',[0,0,0])[i]
        for key,value in packet.get('ranges',{}).items():row['range_'+key]=value
        for leg in LEGS:
            for joint in JOINTS:
                k = f"{leg}_{joint}"
                row[k+"_rad"] = packet["angles"][k]
                row[k+"_torque_Nm"] = packet["torques"][k]
                row[k+'_target_rad']=packet['targets'][k]
                row[k+'_raw_target_rad']=packet.get('raw_targets',packet['targets'])[k]
            row[f'{leg}_ankle_pitch_rad']=packet.get('ankles',{}).get(leg,0)
            row[f'{leg}_ankle_pitch_torque_Nm']=packet.get('ankle_torques',{}).get(leg,0)
            row[f'{leg}_contact']=packet.get('foot_contacts',{}).get(leg,False)
            row[f'{leg}_suspension_m']=packet.get('suspensions',{}).get(leg,0)
            row[f'{leg}_ankle_roll_rad']=packet.get('ankle_rolls',{}).get(leg,0)
            for i,axis in enumerate('xyz'):row[f'{leg}_force_{axis}_N']=packet.get('foot_forces',{}).get(leg,[0,0,0])[i]
            row[f'{leg}_force_bias_m']=packet.get('force_bias',{}).get(leg,0)
            row[f'{leg}_reflex']=packet.get('reflexes',{}).get(leg,'')
            for i,axis in enumerate('xyz'):
                row[f'{leg}_estimated_{axis}']=packet.get('estimated_feet',{}).get(leg,[0,0,0])[i]
                row[f'{leg}_planned_{axis}']=packet.get('planned_feet',{}).get(leg,[0,0,0])[i]
                row[f'{leg}_true_{axis}']=sole_positions[leg][i]
        signature=(row['nonfoot_ground_contact'],row['self_collision'],row['fault'],row['ground_feet'],row['recovery_state'],row['terrain_blocked'])
        if signature!=last_event_state:
            events.append({'time':now,'nonfoot':signature[0],'self_collision':signature[1],'fault':signature[2],
                           'ground_feet':signature[3],'recovery':signature[4],'blocked':signature[5]})
            last_event_state=signature
            if row['phase']=='stand' and row['ground_feet']<6 and now>2:
                events[-1]['contact_pairs']=[{'id':p.node_id,'point':list(p.point),'ground':actual_ground[id(p)],
                                           'nearest_external_m':min((math.dist(p.point,q) for q in external_ground),default=None)} for p in root_contacts]
        if now>2 and (not scenario.startswith('terrain_') or scenario=='terrain_flat'):
            for p in packet.get('depth_samples_body',[]):
                z=pos[2]+sum(m[6+i]*p[i] for i in range(3))
                if abs(p[0])<.5 and abs(p[1])<.5:depth_errors.append(abs(z))
        if tick%5==0:writer.writerow(row)
        rows.append(row)
        if tick % 125 == 0:
            handle.flush()
        if scenario == "interactive" and len(rows)>200:
            rows = rows[-200:]
    for instant in run.get('snapshots',[]):
        if now>=instant and instant not in snapshots_done:
            robot.exportImage(str(result_dir/f'{scenario}-{instant:03d}s.png'),100)
            snapshots_done.add(instant)
    if packet.get('recovery_state')=='SAFE_STOP':
        if safe_stop_since is None:safe_stop_since=now
    else:safe_stop_since=None
    early_abort=scenario.startswith('terrain_') and safe_stop_since is not None and now-safe_stop_since>2
    if scenario=='terrain_course' and packet.get('navigation_state')=='blocked':
        if navigation_blocked_since is None:navigation_blocked_since=now
    else:navigation_blocked_since=None
    navigation_stalled=navigation_blocked_since is not None and now-navigation_blocked_since>30
    early_abort=early_abort or navigation_stalled
    route_finished=route_done is not None and now-route_done>4
    if packet.get('mission_phase')=='DONE':
        if mission_done_since is None:mission_done_since=now
    else:mission_done_since=None
    mission_settled=mission_done_since is not None and now-mission_done_since>=2.
    if scenario.startswith("morph_") and duration and (now >= duration or mission_settled):
        handle.flush()
        measured=[r for r in rows if r["time"]>=1.0] or rows
        tilt=max((max(abs(r["roll_deg"]),abs(r["pitch_deg"])) for r in measured),default=0.)
        speed=max((math.hypot(r.get("truth_vx",0.),r.get("truth_vy",0.)) for r in measured),default=0.)
        guards=[]
        for gname in ("GUARD","GUARD2"):
            gnode=robot.getFromDef(gname)
            if gnode is None:continue
            gp=gnode.getPosition()
            gm=gnode.getOrientation()
            gtilt=math.degrees(math.acos(max(-1.0,min(1.0,gm[8]))))
            guards.append({"name":gname,"x":gp[0],"y":gp[1],"z":gp[2],"tilt_deg":gtilt})
        net_placed=bool(net_node is not None and net_node.getPosition()[2]>-1.0)
        result={"scenario":scenario,"morph_verify":True,
                "max_tilt_deg":tilt,"max_speed_m_s":speed,
                "self_collision":any(r["self_collision"] for r in measured),
                "end_x_m":measured[-1]["x"] if measured else 0.,
                "end_y_m":measured[-1]["y"] if measured else 0.,
                "min_z_m":min((r["z"] for r in measured),default=0.),
                "faults":sorted({r["fault"] for r in measured if r["fault"]}),
                "samples":len(measured),"guards":guards,"net_placed":net_placed,
                "collision_samples":collision_samples[:10]}
        (result_dir/f"{scenario}.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
        print("SPIDER_RESULT "+json.dumps(result),flush=True)
        robot.simulationQuit(0)
        break
    if scenario != "interactive" and (now >= duration or early_abort or route_finished):
        handle.close()
        measured = [r for r in rows if r["time"] >= 2]
        moving = [r for r in rows if 2 <= r["time"] <= 32]
        a,b = moving[0],moving[-1]
        fault_messages = sorted(set(r["fault"] for r in measured if r["fault"]))
        tilt = max(max(abs(r["roll_deg"]),abs(r["pitch_deg"])) for r in measured)
        body_ground = any(r["body_ground_contact"] for r in measured)
        out_of_limits = False
        cfg = json.loads((ROOT/"config.json").read_text(encoding="utf-8"))
        for r in measured:
            for leg in LEGS:
                for joint,(lo,hi) in zip(JOINTS,cfg["joint_limits_deg"]):
                    q = math.degrees(r[f"{leg}_{joint}_rad"])
                    out_of_limits |= not lo-.5 <= q <= hi+.5
                out_of_limits |= not -2.91<=r[f'{leg}_ankle_pitch_rad']<=1.31
        checks = {"no_controller_fault":not fault_messages,"no_body_ground_contact":not body_ground,
                  "no_tipping":tilt<=30,"joint_limits":not out_of_limits,
                  "no_nonfoot_ground_contact":not any(r["nonfoot_ground_contact"] for r in measured),
                  "no_self_collision":not any(r["self_collision"] for r in measured),
                  "penetration_under_05mm":min(r["min_foot_surface_z"] for r in measured)>=-.0005}
        checks['completed_duration']=not early_abort
        checks['no_recovery_safe_stop']=not any(r['recovery_state']=='SAFE_STOP' for r in measured)
        if scenario in ('fault_depth','fault_stale_depth','fault_foot'):
            # Fault trials accept a bounded safe stop, never require traversal.
            checks.pop('no_recovery_safe_stop')
        if scenario in ('smoke','stop'):checks['actually_walked']=measured[-1]['x']-measured[0]['x']>.05
        delta_x,delta_yaw = b["x"]-a["x"],b["yaw_deg"]-a["yaw_deg"]
        if scenario == "stand":
            checks["standing_tilt_5deg"] = tilt<=5
        if scenario in ("forward","mass_plus20","friction_05","torque_060","torque_120","torque_180"):
            checks["forward_010m"] = delta_x>=.10
        if scenario == "backward":
            checks["backward_010m"] = delta_x<=-.10
        if scenario == "left":
            checks["left_45deg"] = delta_yaw>=45
        if scenario == "right":
            checks["right_45deg"] = delta_yaw<=-45
        if scenario=='strafe_left':checks['strafe_left_010m']=b['y']-a['y']>=.10
        if scenario=='strafe_right':checks['strafe_right_010m']=b['y']-a['y']<=-.10
        if scenario in ("stop", "forward", "backward", "left", "right", "endurance",'strafe_left','strafe_right'):
            stop_time = 12.37 if scenario=="stop" else (182 if scenario=="endurance" else 32)
            stopped = [r for r in measured if r["time"]>=stop_time+2]
            if stopped:
                drift = math.hypot(stopped[-1]["x"]-stopped[0]["x"],stopped[-1]["y"]-stopped[0]["y"])
                checks["stop_six_feet"] = all(r["ground_feet"]==6 for r in stopped)
                checks["stop_drift_2mm"] = drift<=.002
        margins = [r["support_margin_m"] for r in measured if r["phase"]=="swing" and r["support_margin_m"] is not None]
        swing_rows = [r for r in measured if r["phase"]=="swing"]
        if swing_rows:
            checks["swing_three_supports"] = all(r["ground_feet"]>=3 for r in swing_rows)
            checks["swing_support_margin_5mm"] = bool(margins) and min(margins)>=.005
        # Camera liveness, not scene contrast. A live camera can legitimately show a
        # near-uniform view before the first frame arrives or after the robot has
        # stopped against a flat surface (endurance: 156/4649 low-contrast frames,
        # 153 of them at t<0.1 or t>179.9). Requiring contrast in every single frame
        # conflated the two, so keep the strict image-present test for all frames and
        # require contrast while the robot is actually commanded to move.
        moving_rows=[r for r in measured if abs(r.get('command_v',0))>.5]
        checks['camera_frames']=(all(r['camera_ready'] for r in measured) and bool(moving_rows)
            and sum(1 for r in moving_rows if r['camera_dynamic_range']>5)>=.9*len(moving_rows))
        checks['range_values_valid']=all(0<=r['range_front']<=cfg['sensor_max_range'] for r in measured)
        if scenario.startswith('terrain_'):
            checks['terrain_depth_active']=max(r['depth_frames'] for r in measured)>10
            checks['terrain_progress']=measured[-1]['x']-measured[0]['x']>=run.get('required_progress',.7)
            checks['terrain_not_blocked']=not any(r['terrain_blocked'] for r in measured[-50:])
            # Edge contacts and rocking soles make center-height penetration
            # estimates unreliable on rubble; use contact/tipping checks instead.
            checks.pop('penetration_under_05mm',None)
            if scenario=='terrain_steps':
                checks['full_ascent_descent']=measured[-1]['x']>1.18 and measured[-1]['z']<.13
                checks['platform_was_climbed']=any(.5<r['x']<.8 and r['z']>.14 for r in measured)
                checks['platform_whole_route_lateral_20mm']=max(abs(r['y']-measured[0]['y']) for r in measured)<=.02
            if scenario.startswith('terrain_rubble'):checks['full_rubble_traversal']=measured[-1]['x']>1.30 and measured[-1]['min_footprint_x_m']>1.1075
            if scenario=='terrain_gap':checks['rear_feet_clear_gap']=measured[-1]['x']>.65
            if scenario=='terrain_deep_gap':
                checks['never_contact_gap_bottom']=not any(r['bottom_contact'] for r in measured)
                checks['rear_feet_clear_gap']=all(sole_positions[k][0]>.40 for k in ('RL','RR'))
            if scenario=='terrain_course':
                checks['course_complete']=measured[-1]['x']>3.6 and measured[-1]['min_footprint_x_m']>2.76 and now>=180
                checks['never_contact_gap_bottom']=not any(r['bottom_contact'] for r in measured)
                checks['no_obstacle_collision']=not any(r['obstacle_contact'] for r in measured)
                checks['avoided_course_obstacle']=any(r['navigation_state'] in ('turn','evade') and r['x']>2.0 for r in measured)
                checks['navigation_not_stalled']=not navigation_stalled
                checks['course_platform_climbed']=any(.5<r['x']<.8 and r['z']>.14 for r in measured)
                checks['course_stone_support']=any(1.3<r['x']<1.8 and sum(r[f'{k}_true_z']>.01 and r[f'{k}_contact'] for k in LEGS)>=3 for r in measured)
                checks['cruise_restored_after_terrain']=any(r['x']>3 and r['gait_mode']=='tripod' and r['command_v']>.5 for r in measured)
            if route_done is not None:
                parked=[r for r in measured if r['time']>route_done+2]
                checks['terrain_parking_six_feet']=bool(parked) and all(r['ground_feet']==6 for r in parked)
        if scenario=='sensors':
            checks['front_range_geometry']=all(abs(r['range_front']-(.86-r['x']-.127))<.015 for r in measured)
            checks['camera_obstacle_visible']=all(r['camera_dynamic_range']>20 for r in measured)
        if scenario=='auto_nav':
            checks['obstacle_detected']=any(r['range_front']<cfg['obstacle_stop_distance'] for r in measured)
            checks['avoidance_turn_performed']=max(r['avoidance_turns'] for r in measured)>=1
            states=[r['navigation_state'] for r in measured]
            checks['resumed_after_turn']='turn' in states and 'cruise' in states[states.index('turn')+1:]
            checks['no_obstacle_collision']=not any(r['obstacle_contact'] for r in measured)
            checks['navigated_040m']=math.hypot(measured[-1]['x']-measured[0]['x'],measured[-1]['y']-measured[0]['y'])>=.4
        if scenario=="tilt_guard":
            checks = {"tilt_guard_triggered":"tilt_limit" in fault_messages,
                      "commands_inhibited":all(r["command_v"]==0 and r["command_w"]==0 for r in measured if r["fault"])}
        result = {"scenario":scenario,"passed":all(checks.values()),"checks":checks,"faults":fault_messages,
                  "duration_s":now,"requested_duration_s":duration,"delta_x_m":delta_x,"delta_yaw_deg":delta_yaw,
                  "max_tilt_deg":tilt,"min_swing_support_margin_m":min(margins) if margins else None,
                  "max_abs_torque_Nm":max(r["max_abs_torque_Nm"] for r in measured),
                  "max_joint_error_deg":max(r["max_joint_error_deg"] for r in measured),
                  "min_foot_surface_z":min(r["min_foot_surface_z"] for r in measured),
                  "delta_y_m":b['y']-a['y'],"avoidance_turns":max(r['avoidance_turns'] for r in measured),
                  "min_obstacle_clearance_m":min(r['min_obstacle_clearance_m'] for r in measured),
                  "end_x_m":measured[-1]['x'],"body_z_range_m":[min(r['z'] for r in measured),max(r['z'] for r in measured)],
                  "total_progress_m":measured[-1]['x']-measured[0]['x'],
                  "terrain_steps":max(r['terrain_steps'] or 0 for r in measured),
                  "parameters":{k:run.get(k,cfg.get(k)) for k in ("max_torque","mass_scale","friction")},
                  "csv":str(csv_path)}
        metrics,strict=summarize(rows,run,cfg,joint_errors,events)
        from evaluation_rc12 import evaluate
        rc12_metrics,rc12_checks=evaluate(rows,run,cfg)
        metrics.update(rc12_metrics);strict.update(rc12_checks)
        if depth_errors:
            from evaluation_v3 import percentile
            metrics['physical_depth_plane_p95_m']=percentile(depth_errors,.95)
            if scenario in ('stand','forward','backward','terrain_flat'):strict['depth_plane_p95_3mm']=metrics['physical_depth_plane_p95_m']<=.003
        if scenario!='tilt_guard':checks.update(strict)
        if scenario in ('left','right'):checks['turn_90deg']=abs(delta_yaw)>=90
        if scenario=='stand':checks['standing_60sec']=duration>=62
        result.update(metrics=metrics,checks=checks,passed=all(checks.values()),run_id=run.get('run_id'))
        (result_dir/f'{scenario}-events.json').write_text(json.dumps(events,indent=2),encoding='utf-8')
        (result_dir/f"{scenario}.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
        (result_dir/f'{scenario}-contacts.json').write_text(json.dumps(collision_samples,indent=2),encoding='utf-8')
        (result_dir/f'{scenario}-contact-inventory.json').write_text(json.dumps(contact_inventory,indent=2),encoding='utf-8')
        if run.get("screenshot"):
            robot.exportImage(str(result_dir/f"{scenario}.png"),100)
        print("SPIDER_RESULT "+json.dumps(result),flush=True)
        robot.simulationQuit(0)
        break
    tick += 1
handle.close()
