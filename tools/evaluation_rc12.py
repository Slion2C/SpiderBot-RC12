"""Additional RC12 acceptance; physical truth is available only here."""
import math
from statistics import mean
from evaluation_v3 import percentile


def evaluate(rows,run,cfg):
    metrics={};checks={}
    stable=[r for r in rows if r['time']>=2.]
    if not stable:return metrics,{'rc12_samples':False}
    metrics['controller_wall_ms_p95']=percentile([r['controller_wall_ms'] for r in stable],.95)
    metrics['controller_wall_ms_mean']=mean(r['controller_wall_ms'] for r in stable)
    metrics['speed_feedback_failures_max']=max(r['speed_failed_cycles'] for r in stable)
    metrics['suspension_stop_ratio']=mean(r['suspension_stop'] for r in stable)
    moves=[r for r in stable if 5<=r['time']<=min(32,run['duration']-4) and abs(r['command_v'])>.5]
    if moves:
        sign=1 if moves[0]['command_v']>0 else -1
        metrics['truth_forward_velocity_mean_m_s']=mean(sign*r['truth_vx'] for r in moves)
        metrics['estimated_forward_velocity_mean_m_s']=mean(sign*r['estimated_vx'] for r in moves)
    if run['scenario'] in ('forward','backward'):
        checks['flat_tilt_5deg']=max(max(abs(r['roll_deg']),abs(r['pitch_deg'])) for r in stable)<=5
    if run.get('action') or run.get('action_timeline'):
        name=run.get('action','cycles')
        executed=[r for r in rows if r['action_name']]
        checks['action_was_started']=bool(executed)
        checks['action_completed']=bool(executed) and executed[-1]['action_result']=='passed'
        checks['action_no_failure']=not any(r['action_failure'] for r in executed)
        metrics['action_results']=sorted({(r['action_name'],r['action_result'],r['action_failure']) for r in executed})
        flight=best=0.
        for r in stable:
            flight=flight+cfg['time_step_ms']/1000 if r['ground_feet']==0 else 0.
            best=max(best,flight)
        metrics['truth_max_flight_s']=best
        metrics['minimum_true_sole_z_m']=min(min(r[f'{leg}_true_z'] for leg in ('FL','ML','RL','FR','MR','RR')) for r in stable)
        airborne=[r for r in stable if r['ground_feet']==0]
        metrics['airborne_minimum_true_sole_z_m']=(min(min(r[f'{leg}_true_z'] for leg in ('FL','ML','RL','FR','MR','RR')) for r in airborne) if airborne else None)
        landing_window=[r for r in stable if r['time']>=3.]
        metrics['landing_peak_foot_force_N']=max((abs(r.get(f'{leg}_force_z_N',0.)) for r in landing_window for leg in ('FL','ML','RL','FR','MR','RR')),default=0.)
        if name=='airborne_jump_experimental':
            checks['flight_100ms']=best>=.100
            landing=[r for r in stable if r['time']>=4.5]
            checks['landing_2s']=bool(landing) and all(r['ground_feet']==6 for r in landing)
            checks['landing_tilt_10deg']=bool(landing) and max(max(abs(r['roll_deg']),abs(r['pitch_deg'])) for r in landing)<=10
        if name in ('crouch','stand','body_hop','hop'):
            action_rows=[r for r in executed if r['action_phase'] not in ('idle','failed')]
            checks['pose_four_contacts']=bool(action_rows) and all(r['ground_feet']>=4 for r in action_rows)
        if name=='cycles':
            completions=0;prior='';counts={k:0 for k in ('crouch','stand','body_hop')}
            for r in rows:
                if r['action_result']=='passed' and prior!='passed':
                    completions+=1
                    if r['action_name'] in counts:counts[r['action_name']]+=1
                prior=r['action_result']
            metrics['completed_action_count']=completions
            metrics['completed_actions_by_name']=counts
            checks['sixty_actions_completed']=completions>=60
            checks['twenty_each_pose_action']=all(n>=20 for n in counts.values())
            action_rows=[r for r in executed if r['action_phase'] not in ('idle','failed')]
            checks['pose_four_contacts']=bool(action_rows) and all(r['ground_feet']>=4 for r in action_rows)
    return metrics,checks
