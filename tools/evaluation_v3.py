"""Truth-only acceptance calculations. Never imported by the robot controller."""
import math
from statistics import mean


def percentile(values,p):
    v=sorted(values)
    return v[min(len(v)-1,max(0,math.ceil(p*len(v))-1))] if v else None


def sole_geometry(origin,m,size):
    # Webots orientation matrix is row-major; pad center is -thickness/2.
    axes=[[m[i*3+j] for i in range(3)] for j in range(3)]
    center=[origin[i]-axes[2][i]*size[2]/2 for i in range(3)]
    half=[v/2 for v in size]
    corners=[[center[i]+sum(sign[j]*half[j]*axes[j][i] for j in range(3)) for i in range(3)]
             for sign in ((x,y,z) for x in (-1,1) for y in (-1,1) for z in (-1,1))]
    return center,axes,half,corners


def overlap_depth(a,b):
    """SAT minimum translation of two OBBs; zero for disjoint boxes."""
    ca,aa,ha=a[:3]
    cb,ab,hb=b[:3]
    directions=aa+ab
    for x in aa:
        for y in ab:directions.append([x[1]*y[2]-x[2]*y[1],x[2]*y[0]-x[0]*y[2],x[0]*y[1]-x[1]*y[0]])
    result=math.inf
    for axis in directions:
        length=math.sqrt(sum(v*v for v in axis))
        if length<1e-9:continue
        axis=[v/length for v in axis]
        r1=sum(h*abs(sum(x*y for x,y in zip(ax,axis))) for h,ax in zip(ha,aa))
        r2=sum(h*abs(sum(x*y for x,y in zip(ax,axis))) for h,ax in zip(hb,ab))
        d=abs(sum((x-y)*v for x,y,v in zip(ca,cb,axis)))
        overlap=r1+r2-d
        if overlap<=0:return 0.
        result=min(result,overlap)
    return result


def summarize(rows,run,cfg,joint_errors,events):
    measured=[r for r in rows if r['time']>=2]
    if not measured:return {},{}
    aligned=measured[0]
    offset=aligned['z']-aligned['estimated_z']
    drift=[abs(r['estimated_z']+offset-r['z']) for r in measured]
    move=[r for r in measured if 5<=r['time']<=min(32,run['duration']-4) and abs(r['command_v'])>.5]
    metrics={'estimated_height_error_max_m':max(drift),'estimated_height_error_p95_m':percentile(drift,.95),
             'joint_error_p95_deg':percentile(joint_errors,.95),
             'joint_error_max_deg':max(joint_errors,default=0),
             'geometry_penetration_max_m':max(r.get('geometry_penetration_m',0) for r in measured),
             'reference_idle_ratio':mean(math.hypot(r['reference_vx'],r['reference_vy'])<cfg['cruise_speed']*.1 for r in move) if move else None,
             'full_rate_samples':len(measured),'event_count':len(events)}
    # Support-gate decomposition: which rejection reason actually blocks liftoffs.
    if 'gate_reason' in aligned:
        def count_gate(field):
            return sum(1 for r in measured if float(r.get(field,0) or 0)>0)
        metrics['gate_reason_counts']={k:sum(1 for r in measured if (r.get('gate_reason') or 'unknown')==k)
                                       for k in ('contacts','support_margin','ok','unknown')}
        metrics['gate_block_frames']={'low_load':count_gate('gate_low_load'),
                                      'high_residual':count_gate('gate_high_residual'),
                                      'no_contact':count_gate('gate_no_contact'),
                                      'swing':count_gate('gate_swing')}
    # Cadence budget: swing + handover against the available half cycle.
    if 'half_cycle_s' in aligned and move:
        def series(field):
            return [float(r.get(field,0) or 0) for r in move]
        metrics['cadence_budget']={'period_s_mean':mean(series('period_s')),
                                   'half_cycle_s_mean':mean(series('half_cycle_s')),
                                   'swing_s_max':max(series('swing_duration_s')),
                                   'swing_s_mean':mean(series('swing_duration_s')),
                                   'settling_s_max':max(series('settling_s')),
                                   'due_delta_s_mean':mean(series('due_delta_s'))}
    limit=run.get('max_torque',cfg['max_torque'])
    saturated=[r['max_abs_torque_Nm']>=.98*limit for r in measured]
    longest=count=0
    for hit in saturated:
        count=count+1 if hit else 0
        longest=max(longest,count)
    metrics['any_joint_saturation_ratio']=mean(saturated)
    metrics['longest_any_joint_saturation_s']=longest*cfg['time_step_ms']/1000
    metrics['truth_path_length_m']=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(measured,measured[1:]))
    metrics['truth_mean_path_speed_m_s']=metrics['truth_path_length_m']/max(.008,measured[-1]['time']-measured[0]['time'])
    checks={'estimate_height_drift_5mm':max(drift)<=.005,
            'geometry_penetration_limit':metrics['geometry_penetration_max_m']<=(.002 if run['scenario'].startswith('terrain_') else .001)}
    if move:
        elapsed=move[-1]['time']-move[0]['time']
        direction=1 if move[0]['command_v']>0 else -1
        metrics['steady_speed_m_s']=direction*(move[-1]['x']-move[0]['x'])/elapsed if elapsed else 0.
        metrics['lateral_excursion_m']=max(abs(r['y']-move[0]['y']) for r in move)
    if run['scenario'] in ('forward','backward','speed60'):
        checks.update(speed_90percent=metrics.get('steady_speed_m_s',0)>=run.get('cruise_speed',cfg['cruise_speed'])*.9,
                      lateral_20mm=metrics.get('lateral_excursion_m',1)<=.02,
                      reference_idle_under10percent=metrics['reference_idle_ratio'] is not None and metrics['reference_idle_ratio']<.1,
                      tracking_p95_5deg=metrics['joint_error_p95_deg'] is not None and metrics['joint_error_p95_deg']<=5,
                      tracking_max_12deg=metrics['joint_error_max_deg']<=12)
    moving=lambda r:any(abs(float(r.get(k,0)))>1e-4 for k in ('command_v','command_w','command_strafe'))
    stops=[]
    for i in range(1,len(measured)):
        if moving(measured[i-1]) and not moving(measured[i]):
            end=next((j for j in range(i+1,len(measured)) if moving(measured[j])),len(measured))
            section=measured[i:end]
            if not section or section[-1]['time']-section[0]['time']<2:continue
            initial=math.hypot(measured[i-1]['reference_vx'],measured[i-1]['reference_vy'])+abs(measured[i-1]['reference_wz'])
            response=next((r['time']-section[0]['time'] for r in section if math.hypot(r['reference_vx'],r['reference_vy'])+abs(r['reference_wz'])<initial-1e-6),0. if initial<1e-5 else 999.)
            suffix=True;settled=None
            for r in reversed(section):
                suffix=suffix and r['ground_feet']==6 and not r['swing_legs'] and math.hypot(r['x']-section[-1]['x'],r['y']-section[-1]['y'])<=.002
                if suffix:settled=r['time']-section[0]['time']
            stops.append({'time':section[0]['time'],'response_s':response,'settled_s':settled})
    metrics['stops']=stops
    if run['scenario']=='stop_phases':
        checks.update(twenty_stops=len(stops)>=20,stop_response_100ms=all(s['response_s']<=.1 for s in stops),
                      stop_settle_2sec=all(s['settled_s'] is not None and s['settled_s']<=2 for s in stops))
    if run['scenario']=='gait_switch':checks['all_three_gaits']=len({r['gait_mode'] for r in measured})==3
    if run['scenario']=='gait_switch20':
        checks['twenty_gait_switches']=max(r['gait_switches'] for r in measured)>=20
        checks['all_three_gaits']=len({r['gait_mode'] for r in measured})==3
        jumps=[abs(b[f'{leg}_{joint}_raw_target_rad']-a[f'{leg}_{joint}_raw_target_rad']) for a,b in zip(measured,measured[1:])
               for leg in ('FL','ML','RL','FR','MR','RR') for joint in ('hip_yaw','hip_pitch','knee_pitch')]
        metrics['max_raw_target_step_deg']=math.degrees(max(jumps,default=0))
        checks['no_target_jump_3deg']=metrics['max_raw_target_step_deg']<=3
        checks['stop_settle_2sec']=bool(stops) and all(s['settled_s'] is not None and s['settled_s']<=2 for s in stops)
    if run['scenario'] in ('fault_depth','fault_stale_depth','fault_foot'):
        checks['bounded_recovery']=max(r['recovery_attempts'] or 0 for r in measured)<=2
        end=max(run.get('depth_dropout',[0,0])[1],run.get('stale_depth',[0,0])[1],run.get('contact_dropout',{}).get('end',0))
        deadline=max(16.,end+5.)
        metrics['fault_recovery_deadline_s']=deadline
        after=[r for r in measured if r['time']>=deadline]
        checks['fault_recovers_or_stops']=bool(after) and all(r['recovery_state'] in ('WALK','SAFE_STOP') for r in after)
        stopped=[r for r in measured if r['recovery_state']=='SAFE_STOP']
        checks['safe_stop_holds_targets']=not stopped or all(abs(b[f'{leg}_{joint}_target_rad']-a[f'{leg}_{joint}_target_rad'])<1e-9
            for a,b in zip(stopped,stopped[1:]) for leg in ('FL','ML','RL','FR','MR','RR') for joint in ('hip_yaw','hip_pitch','knee_pitch'))
        if run['scenario']=='fault_stale_depth':checks['stale_frames_rejected']=max(r['stale_depth_rejections'] for r in measured)>0
    if run['scenario'] in ('hop','crouch'):
        z=[r['z'] for r in measured]
        checks['action_completed']=any(r.get('action_phase','')=='idle' for r in measured)
        checks['no_tilt']=max(abs(r['roll_deg']) for r in measured)<=10 and max(abs(r['pitch_deg']) for r in measured)<=10
        metrics['action_body_z_range_m']=(min(z),max(z))
        if run['scenario']=='hop':
            checks['bounded_hop_motion']=max(z)-min(z)>=.008 and max(z)-min(z)<=.10
    return metrics,checks
