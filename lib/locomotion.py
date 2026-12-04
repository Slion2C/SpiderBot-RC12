"""Continuous locomotion orchestration: measured state -> constrained leg tasks."""
import math
from statistics import median
from kinematics import LEGS,neutral,rotate,support_point
from frames import margin,convex_hull,to_local,to_body
from elevation_map import ElevationMap
from foothold_planner import FootholdPlanner
from gait_scheduler import GaitScheduler
from contact_reflex import Swing,Recovery,quintic
from body_controller import BodyController
from action_controller import ActionController
from speed_manager import SpeedManager,MotionCommand


class Locomotion:
    def __init__(self,cfg,terrain=False):
        self.cfg=cfg
        self.terrain=terrain
        self.grid=ElevationMap(cfg)
        self.planner=FootholdPlanner(cfg,self.grid)
        self.scheduler=GaitScheduler('wave' if terrain else 'tripod',cfg.get('gait_periods'),cfg.get('gait_duty_factors'))
        self.handover=cfg.get('terrain_handover_seconds',.4)
        self.body=BodyController(cfg)
        self.recovery=Recovery()
        self.feet={}
        self.normals={k:[0,0,1] for k in LEGS}
        self.swings={}
        self.steps=0
        self.blocked=''
        self.phase='stand'
        self.last_good=None
        self.last_ankles=None
        self.reference_idle=0
        self.fault=''
        self.rough_since=0.
        self.manual_gait=False
        self.ready=False
        self.previous_contacts={k:False for k in LEGS}
        self.probe_bases={}
        self.wait_reason=''
        self.flat_since=None
        # Last support-gate verdict, decomposed by rejection reason (telemetry only).
        self.gate_diag={'usable':0,'swing':0,'no_contact':0,'low_load':0,'high_residual':0,'size':0,'reason':''}
        self.stride_period_scale=1.
        self.timing={'period':0.,'period_scale':1.,'stride_cap':1.,'swing':0.,'settling':0.,'due_delta':0.,'half_cycle':0.}
        self.map_coverage={}
        self.next_adaptation=0.
        self.ground_heights={}
        self.stance_heights={}
        self.loss_times={k:0. for k in LEGS}
        self.failed_legs=set()
        # Legs whose contact bit contradicts measured load for long enough to be
        # treated as a channel fault: hold stance, never lift, never probe.
        self.fault_times={k:0. for k in LEGS}
        self.sensor_fault=set()
        self.force_bias={k:0. for k in LEGS}
        self.settling={}
        self.was_moving=False
        self.probe_origin_z=None
        self.recovery_reseated=set()
        self.landing_checks={}
        self.action=ActionController(cfg)
        self.speed_manager=SpeedManager(cfg)
        self.measured_state=None
        self.physical_command=None
        self.no_foothold_time=0.
        self.ground_hint=None
        self.next_ground_hint=0.
        self.collision_time=0.
        self.suspension_stop=False
        self.transition_target=None
        self.transition_legs=[]
        self.transitioning=False
        self.next_corridor_check=0.
        self.corridor_flat=False
        self.corridor_known=False
        self.corridor_roughness=1.
        self.terrain_speed_scale=1.
        self.action_offset=0.
        self.speed_stop_started=None
        self.ripple_inhibit_until=0.

    def request_action(self,name):
        if self.swings or math.hypot(*self.body.velocity[:2])>.005:return False
        if self.measured_state is None:return False
        if name=='airborne_jump_experimental':
            if not self.jump_preflight():return False
        if name=='recovery' and sum(self.measured_state.contacts.values())>=4 and self.measured_state.confident:
            self.recovery.state='WALK';self.recovery.attempts=0;self.recovery.reason='';self.blocked=''
            self.speed_manager=SpeedManager(self.cfg)
            self.speed_stop_started=None
        return self.action.request(name,self.measured_state,self.terrain)

    def jump_preflight(self):
        """Check the entire pose envelope before permitting experimental thrust."""
        state=self.measured_state
        if (state is None or not all(state.contacts.values()) or not state.confident or
                max(abs(v) for v in state.rpy[:2])>math.radians(3) or self.suspension_stop or
                self.recovery.state!='WALK' or self.last_good is None):return False
        saved=self.body.position[:]
        try:
            for offset in (-.025,-.0125,0.,.015,.030,.045):
                self.body.position=[saved[0],saved[1],saved[2]+offset]
                joints,ankles=self.body.solve(self.feet,self.normals,{k:0. for k in LEGS})
                if any(not math.radians(lo+4)<=q<=math.radians(hi-4)
                       for angles in joints.values() for q,(lo,hi) in zip(angles,self.cfg['joint_limits_deg'])):return False
                if any(not -2.83<=q<=1.23 for q in ankles.values()):return False
            return True
        except ValueError:return False
        finally:self.body.position=saved

    @property
    def swing_legs(self):return tuple(self.swings)

    def request_gait(self,mode):
        self.manual_gait=True
        self.scheduler.request(mode)

    def adopt_measured_feet(self,feet):
        """Plant the foot plan on measured soles after a wheel-to-leg handoff.

        A contact re-acquire presses back to the stored stance height. The
        pre-wheel book is z=0. Wheel odometry leaves the estimator soles about
        12 mm higher, and pressing toward the old book drives that foot through
        the floor.
        """
        self.feet={leg:feet[leg][:] for leg in LEGS}
        self.ground_heights={leg:self.feet[leg][2] for leg in LEGS}
        self.stance_heights=dict(self.ground_heights)
        self.previous_contacts={leg:True for leg in LEGS}
        self.swings.clear()
        self.settling.clear()
        self.ready=True
        for leg in LEGS:self.loss_times[leg]=0.

    def reset_recovery(self,state=None):
        """Clear latched recovery/speed-stop states on operator reset or mode switch."""
        self.recovery.state='WALK'
        self.recovery.elapsed=0.
        self.recovery.attempts=0
        self.recovery.reason=''
        self.speed_stop_started=None
        self.speed_manager.cycles_failed=0
        self.speed_manager.should_safe_stop=False
        self.speed_manager.window=0.
        self.speed_manager.target_integral=0.
        self.speed_manager.actual_integral=0.
        self.speed_manager.warmup=0.
        self.blocked=''
        self.probe_origin_z=None
        self.no_foothold_time=0.
        self.transitioning=False
        self.transition_target=None
        self.transition_legs=[]
        self.failed_legs.clear()
        for leg in LEGS:self.loss_times[leg]=0.
        if state is not None:
            self.adopt_measured_feet(state.feet)
            self.body.position=state.position[:]
            self.body.rpy=[0.,0.,state.rpy[2]]
            self.body.velocity=[0.,0.,0.]
            self.body.limited=''

    def update(self,now,dt,command,state,suspensions,walls=None,loads=None):
        self.measured_state=state
        self.physical_command=command if isinstance(command,MotionCommand) else None
        if self.physical_command:
            mc=self.physical_command
            if mc.gait_hint:self.request_gait(mc.gait_hint)
            if mc.target_height is not None:
                self.body.height_override=max(.08,min(.14,mc.target_height))
            base_speed={'tripod':self.cfg['cruise_speed'],'ripple':self.cfg['ripple_speed'],'wave':self.cfg['wave_speed']}[self.scheduler.mode]
            speed=max(base_speed,abs(mc.vx)) if not self.terrain else base_speed
            turn_max=self.cfg.get('terrain_turn_rate',.12) if self.terrain else max(self.cfg.get('flat_turn_rate',.25),abs(mc.wz))
            lat_max=min(speed,max(self.cfg.get('lateral_speed',.035),abs(mc.vy)))
            command=[max(-1.,min(1.,mc.vx/speed)) if speed>1e-6 else 0.,
                     max(-1.,min(1.,mc.wz/turn_max)) if turn_max>1e-6 else 0.,
                     max(-1.,min(1.,mc.vy/lat_max)) if lat_max>1e-6 else 0.]
            if mc.stop_requested:command=[0.,0.,0.]
        if self.action.active or self.action.completed:
            action_was_active=self.action.active
            self.action_offset=self.action.update(dt,state,self.recovery.state)
            if action_was_active and self.action.failure and self.action.failure!='cancelled_by_operator':
                self.recovery.hold('action:'+self.action.failure)
            if self.action.active:command=self.action.travel_command()

        else:self.action_offset=0.
        if self.speed_stop_started is not None:command=[0.,0.,0.]
        moving=any(abs(v)>.0001 for v in command)
        if not moving and self.was_moving and self.terrain:
            for swing in self.swings.values():swing.request_stop()
        if not moving and self.was_moving and not self.terrain:
            for leg,s in list(self.swings.items()):
                remaining=s.duration-s.elapsed
                if remaining>1.4:
                    self.swings[leg]=Swing(self.feet[leg],s.target,1.4,self.cfg.get('flat_swing_height',.006),s.normal)
        self.was_moving=moving
        for leg,(start,anchor,elapsed,duration) in list(self.settling.items()):
            # Flat ground: release as soon as the landed foot is debounced and
            # actually carrying load, so the 80 ms window never eats the half cycle.
            early_settled=(not self.terrain and elapsed+dt>=self.cfg.get('flat_early_settle_seconds',.024) and state.contacts.get(leg,False)
                           and (not loads or loads.get(leg,0.)>=.4))
            if elapsed+dt>=duration or early_settled:del self.settling[leg]
            else:self.settling[leg]=(start,anchor,elapsed+dt,duration)
        if not self.ready:
            self.feet={k:p[:] for k,p in state.feet.items()}
            self.ground_heights={k:p[2] for k,p in state.feet.items()}
            self.stance_heights=self.ground_heights.copy()
            self.ready=True
        if self.recovery.state=='SAFE_STOP' and self.last_good is not None:
            self.blocked=self.recovery.reason or 'safe_stop'
            self.phase='blocked'
            return self.last_good,self.last_ankles
        for leg in LEGS:
            if leg in getattr(state,'reanchored',()) and leg not in self.swings:
                # An explicit, bounded slip repair is different from raw contact chatter.
                prior=self.feet[leg][:]
                self.feet[leg]=state.feet[leg][:]
                self.stance_heights[leg]=self.feet[leg][2]
                self.feet[leg][2]-=.0015
                if not self.terrain:self.settling[leg]=(prior,state.feet[leg][:],0.,self.cfg.get('flat_settling_seconds',.08))
            if loads and leg not in self.swings and now>1:
                load=loads[leg]
                minimum=1.0 if self.terrain else .6
                gain=.003 if self.terrain else .002
                change=gain*max(0.,minimum-load)*dt-.001*max(0.,load-6)*dt
                self.force_bias[leg]=max(0.,min(.006 if self.terrain else .003,self.force_bias[leg]+change))
            if leg not in self.swings and now>1:
                if not state.contacts[leg]:
                    self.loss_times[leg]+=dt
                    # A lost bit while the foot still carries load is a channel fault,
                    # not a floating foot. Probing downward then presses the sole into
                    # ground, so a sustained conflict switches the leg to fault mode:
                    # hold stance height, never lift it, never start recovery for it.
                    if (loads or {}).get(leg,0.)>.15:
                        self.fault_times[leg]+=dt
                        if self.fault_times[leg]>=.3:self.sensor_fault.add(leg)
                    else:self.fault_times[leg]=0.
                    if leg in self.sensor_fault:
                        self.feet[leg][2]=self.stance_heights[leg]
                    elif leg not in self.failed_legs:
                        probing=self.recovery.state=='PROBE'
                        self.feet[leg][2]=max(self.stance_heights[leg]-(.020 if probing else .0045),self.feet[leg][2]-(0. if probing else .012*dt))
                    if now>2 and self.loss_times[leg]>1 and leg not in self.sensor_fault:
                        self.recovery.hold('stance_contact_lost:'+leg)
                elif not self.previous_contacts[leg]:
                    self.sensor_fault.discard(leg)
                    self.fault_times[leg]=0.
                    # A brief contact dropout does not establish a new landing.
                    # Keep horizontal stance anchors to avoid a pose-error ratchet.
                    if leg in self.failed_legs:
                        self.feet[leg]=state.feet[leg][:]
                        self.stance_heights[leg]=self.feet[leg][2]
                        self.failed_legs.remove(leg)
                    base=self.stance_heights[leg]
                    target=max(base-.0045,min(base-.0015,state.feet[leg][2]-.0015))
                    self.feet[leg][2]=target
                if state.contacts[leg]:
                    self.loss_times[leg]=0.
                    self.sensor_fault.discard(leg)
                    self.fault_times[leg]=0.
        self.previous_contacts=state.contacts.copy()
        for leg in LEGS:
            if state.contacts[leg] and leg not in self.swings:
                self.ground_heights[leg]=state.feet[leg][2]
        for leg,swing in list(self.swings.items()):
            prior=self.feet[leg][:]
            wall=(walls or {}).get(leg,False)
            safe_landing=False
            actual=state.feet[leg]
            self.landing_checks[leg]={'time':now,'actual':actual[:],'target':swing.target[:],
                'xy_error':math.dist(actual[:2],swing.target[:2]),'contact':state.contacts[leg],
                'wall':wall,'patch':None,'elapsed':swing.elapsed,'duration':swing.duration}
            if self.terrain and state.contacts[leg] and not wall and math.dist(actual[:2],swing.target[:2])<=.060:
                from kinematics import hip
                local=to_body(actual,state.position,state.rpy)
                hx,hy=hip(leg,self.cfg)
                heading=state.rpy[2]+math.atan2(local[1]-hy,local[0]-hx)
                patch=self.grid.patch(actual[0],actual[1],now,heading)
                self.landing_checks[leg]['patch']=patch
                safe_landing=patch is not None and abs(actual[2]-patch['height'])<.008
            elif not self.terrain and state.contacts[leg] and not wall:
                # This mode explicitly assumes the known flat floor. A loaded
                # sole landing slightly off target is not a vertical wall.
                safe_landing=math.dist(actual[:2],swing.target[:2])<=.025 and abs(actual[2]-swing.target[2])<.008
            self.feet[leg]=swing.update(dt,state.contacts[leg],actual,wall,safe_landing)
            self.landing_checks[leg]['safe']=safe_landing
            self.landing_checks[leg]['reflex']=swing.reflex
            if swing.done:
                if self.terrain:
                    ankle=[swing.target[i]+self.cfg['foot_pad_size'][2]*swing.normal[i] for i in range(3)]
                    relative=to_body(ankle,state.position,state.rpy)
                    compatible=to_local(relative,self.body.position,self.body.rpy)
                    compatible=[compatible[i]-self.cfg['foot_pad_size'][2]*swing.normal[i] for i in range(3)]
                    # Keep the new support command in the same reference
                    # frame as the existing stance legs. Pulling it from the
                    # measured pose to the nominal world target drags a loaded
                    # foot whenever body tracking has a yaw/pitch offset.
                    support_anchor=[compatible[0],compatible[1],swing.target[2]]
                    self.settling[leg]=(compatible,support_anchor,0.,self.handover)
                # Flat ground needs the measured 80 ms load-transfer window: 30 ms
                # closes the three-support gate before the landed foot carries
                # load and stalls the gait. Terrain keeps the short handover.
                else:self.settling[leg]=(prior,swing.target[:],0.,.03 if self.terrain else self.cfg.get('flat_settling_seconds',.08))
                self.feet[leg]=support_anchor[:] if self.terrain else swing.target[:]
                self.stance_heights[leg]=self.feet[leg][2]
                self.feet[leg][2]-=.0015
                self.normals[leg]=swing.normal
                del self.swings[leg]
                self.steps+=1
            elif swing.failed:
                self.recovery.hold(swing.failure or 'landing_collision')
                self.failed_legs.add(leg)
                del self.swings[leg]
        supports=[state.feet[k] for k in LEGS if state.contacts[k] and k not in self.swings]
        supported=len(supports)>=3 and margin(supports,state.com[:2])>=.005
        settled_contacts=all(state.contacts[k] for k in LEGS if k not in self.swings)
        if self.recovery.state!='WALK' and self.probe_origin_z is None:self.probe_origin_z=self.body.position[2]
        self.recovery.update(dt,supported,not self.swings and not self.failed_legs and settled_contacts)
        if self.recovery.state=='WALK':
            self.probe_origin_z=None
            self.recovery_reseated.clear()
        elif self.terrain and self.recovery.state=='PROBE' and not self.swings and len(supports)>=4:
            # A loaded foot rejected as a slipping anchor cannot be recovered
            # by pressing it farther down. With four other verified contacts,
            # explicitly lift/reseat it once: the real swing releases its old
            # anchor. This is part of the same bounded 5-second recovery.
            for leg in LEGS:
                if leg in self.sensor_fault:continue
                if state.contacts[leg] or leg in self.recovery_reseated:continue
                if (loads or {}).get(leg,0.)<.6 or (walls or {}).get(leg,False):continue
                if margin(supports,state.com[:2])<self.cfg['support_margin']:continue
                target=state.feet[leg][:]
                proposal=self.planner.choose(leg,target,state.feet[leg],state.position,state.rpy,now,True)
                if proposal is None:continue
                self.swings[leg]=Swing(state.feet[leg],proposal['point'],max(2.,proposal.get('duration',0)),proposal['lift'],proposal['normal'])
                self.feet[leg]=state.feet[leg][:]
                self.recovery_reseated.add(leg)
                self.failed_legs.discard(leg)
                self.force_bias[leg]=0.
                break
        if now>1 and len(supports)<3 and not self.swings:self.recovery.hold('insufficient_support')
        # Preserve the latest measured ground under every foot across swing
        # phases; excluding a swinging foot caused false 15 mm height steps.
        current_ground=median(self.ground_heights.values())
        # Absolute vertical reference from the elevation map, calibrated against the
        # stance feet. Raw map height carried a 4~6 mm offset (depth mast sits ahead of
        # the body), which is why bounding the estimate to it left 6 mm of drift.
        if self.terrain and now>=self.next_ground_hint:
            self.next_ground_hint=now+.1
            try:
                # Skip on confidently flat corridors (the correction only exists for
                # inclines) and while a contact channel is unreliable.
                self.ground_hint=(None if (self.corridor_flat or self.sensor_fault)
                                  else self.map_ground_calibrated(state))
            except Exception:
                # A hint must never take the controller down; fall back to no reference.
                self.ground_hint=None
        if self.terrain and not self.manual_gait and now>2 and now>=self.next_adaptation:
            self.next_adaptation=now+.064
            heights=[p[2] for p in supports]
            patches=[]
            for leg in LEGS:
                n=neutral(leg,self.cfg)
                x,y=rotate(n[0]+command[0]*.06,n[1],self.body.rpy[2])
                patch=self.grid.patch(self.body.position[0]+x,self.body.position[1]+y,now,self.body.rpy[2])
                self.map_coverage[leg]=patch['coverage'] if patch else 0.
                if patch:patches.append(patch)
            observed=heights+[p['height'] for p in patches]
            roughness=max(observed)-min(observed) if observed else 1.
            self.terrain_speed_scale=.8 if roughness>.012 else 1.
            if now>=self.next_corridor_check:
                self.next_corridor_check=now+.256
                ahead=[]
                for leg in LEGS:
                    n=neutral(leg,self.cfg)
                    x,y=rotate(n[0]+command[0]*.20,n[1],self.body.rpy[2])
                    patch=self.grid.patch(self.body.position[0]+x,self.body.position[1]+y,now,self.body.rpy[2])
                    if patch:ahead.append(patch['height'])
                all_heights=observed+ahead
                self.corridor_known=len(ahead)==6
                self.corridor_roughness=max(all_heights)-min(all_heights) if all_heights else 1.
                self.corridor_flat=self.corridor_known and self.corridor_roughness<.004
            if roughness>.012 or len(patches)<6:
                self.scheduler.request('wave')
                self.rough_since=now
                self.flat_since=None
            elif len(patches)==6 and self.corridor_flat and roughness<.004 and max(abs(v) for v in state.rpy[:2])<.052:
                if self.flat_since is None:self.flat_since=now
                if now-self.flat_since>self.cfg.get('adaptive_flat_confirmation_s',2*self.scheduler.period):self.scheduler.request('tripod')
            else:
                self.flat_since=None
                if now>=self.ripple_inhibit_until and self.corridor_known and self.corridor_roughness<.012 and now-self.rough_since>self.cfg.get('adaptive_ripple_confirmation_s',4.) and self.grid.frames>10:self.scheduler.request('ripple')
        if self.scheduler.requested!=self.scheduler.mode and moving and self.transition_target is None:
            self.transition_target=self.scheduler.requested
            # Real single-leg re-centering preserves stance anchors. Never
            # re-label fast-tripod anchors as a long wave stance instantaneously.
            # A leg in channel-fault mode can never be lifted, so it is excluded
            # up front: the switch must still complete on the remaining legs.
            self.transition_legs=sorted([k for k in LEGS if k not in self.sensor_fault],
                key=lambda k:math.dist(state.feet[k][:2],
                to_local(neutral(k,self.cfg),state.position,state.rpy)[:2]),reverse=True)
        self.transitioning=self.transition_target is not None
        speed={'tripod':self.cfg['cruise_speed'],'ripple':self.cfg['ripple_speed'],'wave':self.cfg['wave_speed']}[self.scheduler.mode]
        if self.physical_command and not self.terrain:
            speed=max(speed,abs(self.physical_command.vx))
        if self.terrain:speed*=self.terrain_speed_scale
        requested_speed={'tripod':self.cfg['cruise_speed'],'ripple':self.cfg['ripple_speed'],'wave':self.cfg['wave_speed']}[self.scheduler.requested]
        if not (self.physical_command and not self.terrain):
            speed=min(speed,requested_speed)
        base_period=self.scheduler.periods.get(self.scheduler.mode,1.6)
        max_period_for_stride=(self.cfg.get('terrain_stride_cap',.064) if self.terrain else self.cfg.get('flat_stride_cap',.048))/max(1e-4,speed*self.scheduler.beta)
        stride_period_scale=min(1.,max_period_for_stride/base_period)
        if not self.terrain:
            # A swing plus the handover must fit inside half a cycle, otherwise every
            # liftoff slot slips and the cadence drifts down. Never scale the period
            # below the cadence that the measured swing duration actually allows.
            swing_ref=max((s.duration for s in self.swings.values()),
                          default=base_period*(1-self.scheduler.beta))
            cadence_floor=min(1.,max(.4,2*(swing_ref+self.cfg.get('flat_settling_seconds',.08))/base_period))
            stride_period_scale=max(cadence_floor,stride_period_scale)
        self.stride_period_scale=stride_period_scale
        self.scheduler.scale_period(min(self.speed_manager.stride_scale,stride_period_scale))
        handover_time=({'tripod':2,'ripple':3,'wave':6}[self.scheduler.mode]*self.handover) if self.terrain else 0.
        effective_period=self.scheduler.period+handover_time
        if self.terrain:speed*=self.scheduler.period/effective_period
        if self.swings:
            nominal=base_period*stride_period_scale*(1-self.scheduler.beta)
            speed*=min(1.,nominal/max(s.duration for s in self.swings.values()))
        target_speed=speed
        # Joint phase lag under the position controller costs ~4.5% of the true
        # body speed; command it back on flat ground only, still preview-gated.
        drive_speed=speed if self.terrain else speed*1.045
        flat_turn=self.cfg.get('flat_turn_rate',.25)
        turn_rate=.12 if self.terrain else (max(flat_turn,abs(self.physical_command.wz)) if self.physical_command else flat_turn)
        lat_rate=min(drive_speed,max(self.cfg.get('lateral_speed',.035),abs(self.physical_command.vy) if self.physical_command else 0.))
        physical=MotionCommand.from_legacy(command,drive_speed,lat_rate,turn_rate)
        collision=any((walls or {}).values())
        self.collision_time=self.collision_time+dt if collision else 0.
        self.suspension_stop=any(v<=self.cfg['suspension_limits'][0]+.0001 or v>=self.cfg['suspension_limits'][1]-.0001 for v in suspensions.values())
        feedback_command=MotionCommand.from_legacy(command,target_speed,lat_rate,turn_rate)
        scale=self.speed_manager.update(dt,feedback_command,state.velocity,state.rpy,self.scheduler.period,self.scheduler.mode,
            eligible=not self.transitioning and not self.wait_reason and not self.settling and now>2 and state.confident and self.recovery.state=='WALK' and (not self.action.active or self.action.name in self.action.MISSIONS),
            collision=self.collision_time>.024,stop_contact=self.suspension_stop)
        if self.terrain and not self.manual_gait and self.scheduler.mode=='ripple' and self.speed_manager.cycles_failed:
            self.scheduler.request('wave')
            self.ripple_inhibit_until=now+self.cfg.get('adaptive_ripple_retry_s',60.)
        if self.speed_manager.should_safe_stop:
            if self.speed_stop_started is None:self.speed_stop_started=now
            for swing in self.swings.values():swing.request_stop()
        if self.speed_stop_started is not None:
            scale=0.
            self.speed_manager.status['reason']='speed_tracking_two_cycles_settling'
        velocity=[v*scale for v in (physical.vx,physical.vy,physical.wz)]
        horizon=self.scheduler.stance_horizons()
        if self.terrain:horizon={k:t+handover_time for k,t in horizon.items()}
        preview_feet={k:[p[0],p[1],p[2]-(0. if k in self.swings else self.force_bias[k])] for k,p in self.feet.items()} if self.terrain else self.feet
        for scale in (1.,.7,.4,0.):
            candidate=[v*scale for v in velocity]
            if self.body.preview(preview_feet,self.normals,suspensions,horizon,candidate,self.swings):
                velocity=candidate
                break
        else:velocity=[0.,0.,0.]
        if self.transitioning:velocity=[0.,0.,0.]
        required=3  # Minimum measured support; planned topology is enforced by the scheduler.
        enabled=self.speed_stop_started is None and not self.blocked and self.recovery.state=='WALK' and state.confident and (not self.action.active or self.action.name in self.action.MISSIONS)
        if self.terrain and len(supports)<required:enabled=False
        if self.terrain and loads and sum(loads.values())<4.:enabled=False
        if any(s.reflex=='elevator' for s in self.swings.values()):enabled=False
        normal=self.support_normal(supports) if self.terrain else None
        previous_pose=(self.body.position[:],self.body.rpy[:])
        vertical_rate=self.body.vertical_rate if self.body.vertical_rate is not None else (self.action.vertical_rate if self.action.active else None)
        self.body.update(dt,velocity,state,current_ground,enabled,normal,self.action_offset,
                         vertical_rate,
                         self.body.rpy_offset,self.body.xy_offset)
        if self.recovery.state=='PROBE' and len(supports)>=3:
            # Slower descent: pressing fast turns the recovery itself into a
            # penetration source (measured 0.50 mm in fault_foot at 3 mm/s).
            self.body.position[2]=max(self.probe_origin_z-.003,previous_pose[0][2]-.0015*dt)
            for leg in LEGS:
                if leg in self.sensor_fault:continue
                if leg not in self.swings and not state.contacts[leg] and (loads or {}).get(leg,0.)<.6:
                    if (walls or {}).get(leg,False):
                        self.recovery.state='SAFE_STOP';self.recovery.reason='probe_collision:'+leg
                        break
                    self.feet[leg][2]=max(self.stance_heights[leg]-.020,self.feet[leg][2]-.008*dt)

        proposals={}
        pending_support=[]
        pending_margin_target=None
        self.wait_reason=''
        def allowed(group):
            nonlocal pending_support,pending_margin_target
            if not enabled:return False
            if self.settling:return False
            if self.sensor_fault:
                faulted=[k for k in group if k in self.sensor_fault]
                if faulted:
                    # Never lift a leg whose contact channel contradicts its load;
                    # try the alternate group instead of stalling the gait.
                    self.wait_reason='sensor_fault:'+','.join(faulted)
                    self.scheduler.index+=1
                    return False
            points=[]
            noisy=[]
            diag={'usable':0,'swing':0,'no_contact':0,'low_load':0,'high_residual':0,'size':len(LEGS),'reason':''}
            residuals=getattr(state,'residuals',{})
            # A 4+ leg support set can legitimately leave one leg nearly unloaded
            # (weight shift), so only three-leg Tripod keeps the strict 0.35 N bar.
            min_load=.35 if self.scheduler.mode=='tripod' else .15
            for k in LEGS:
                if k in group:continue
                if k in self.swings:diag['swing']+=1;continue
                if not state.contacts[k]:diag['no_contact']+=1;continue
                if loads and loads.get(k,0.)<min_load:diag['low_load']+=1;continue
                if residuals.get(k,0.)>=.008:
                    # A contacting, loaded leg with a noisy anchor is still physical
                    # support. Keeping it out of the set deadlocked the tripod gait in
                    # auto_nav: the alternate group is exactly 3 legs, so one rejected
                    # support left 2 < required and the robot stopped (171 frames).
                    diag['high_residual']+=1;noisy.append(state.feet[k]);continue
                points.append(state.feet[k]);diag['usable']+=1
            if len(points)<required and noisy:
                points=points+noisy[:required-len(points)]
                diag['usable']=len(points)
            self.gate_diag=diag
            if len(points)<required:
                diag['reason']='contacts'
                self.wait_reason='contacts:'+','.join(k for k in LEGS if state.contacts[k])
                return False
            required_margin=min(self.cfg['support_margin'],.012) if len(points)>=4 else self.cfg['support_margin']
            predicted_com=[state.com[i]+self.body.position[i]-state.position[i] for i in range(2)]
            if margin(points,predicted_com)<required_margin:
                diag['reason']='support_margin'
                pending_support=points
                self.wait_reason='support_margin'
                return False
            for leg in group:
                n=neutral(leg,self.cfg)
                stance_duration=self.scheduler.period*self.scheduler.beta+handover_time
                lead=effective_period-stance_duration*.5 if self.terrain else self.scheduler.period*(1-self.scheduler.beta*.5)
                x,y=rotate(n[0]+velocity[0]*lead,n[1]+velocity[1]*lead,self.body.rpy[2]+velocity[2]*lead)
                desired=[self.body.position[0]+x,self.body.position[1]+y,current_ground]
                proposal=self.planner.choose(leg,desired,state.feet[leg] if self.terrain else self.feet[leg],state.position if self.terrain else self.body.position,state.rpy if self.terrain else self.body.rpy,now,self.terrain,
                                             velocity,self.scheduler.period*(1-self.scheduler.beta),stance_duration if self.terrain else 0.)
                if proposal is None:
                    self.wait_reason='no_safe_foothold'
                    return False
                proposals[leg]=proposal
            duration=max(self.scheduler.period*(1-self.scheduler.beta),max(p.get('duration',0.) for p in proposals.values()))
            dx,dy=rotate(velocity[0]*duration,velocity[1]*duration,self.body.rpy[2])
            future_com=[predicted_com[0]+dx,predicted_com[1]+dy]
            if margin(points,future_com)<required_margin:
                diag['reason']='support_margin'
                pending_support=points
                safe_end=support_point(convex_hull(points),future_com,required_margin+.003)
                pending_margin_target=[safe_end[0]-dx,safe_end[1]-dy]
                self.wait_reason='support_margin'
                return False
            diag['reason']='ok'
            return True
        group=()
        if self.transitioning:
            self.scheduler.clock+=dt
            if moving and enabled and not self.swings and not self.settling and math.hypot(*self.body.velocity[:2])<.002:
                if self.transition_legs:
                    self.transition_legs.sort(key=lambda k:0 if not state.contacts.get(k,False) else 1)
                    leg=self.transition_legs[0]
                    if leg in self.sensor_fault:
                        # Flagged after the switch started: drop it and let the
                        # remaining legs finish so the transition cannot stall.
                        self.transition_legs.pop(0)
                        leg=None
                    if leg:
                        n=neutral(leg,self.cfg)
                        desired=to_local([n[0],n[1],-self.cfg['stance_height']-self.cfg['foot_radius']],state.position,state.rpy)
                        if state.contacts.get(leg,False) and math.dist(state.feet[leg][:2],desired[:2])<.022:
                            self.transition_legs.pop(0)
                            leg=None
                    points=[state.feet[k] for k in LEGS if k!=leg and state.contacts[k]] if leg else []
                    min_pts=5 if sum(1 for k in LEGS if state.contacts[k])>=5 else 4
                    req_m=min(self.cfg['support_margin'],.012) if len(points)>=5 else self.cfg['support_margin']
                    if leg and len(points)>=min_pts and margin(points,state.com[:2])>=req_m:
                        proposal=self.planner.choose(leg,desired,state.feet[leg],state.position,state.rpy,now,self.terrain,
                            [0.,0.,0.],max(.8,self.scheduler.period*(1-self.scheduler.beta)))
                        if proposal:
                            proposals[leg]=proposal;group=(leg,);self.transition_legs.pop(0)
                        elif state.contacts.get(leg,False):
                            # Already safely planted on a slab when neutral falls over a gap:
                            # keep current anchor and let forward wave gait stride across.
                            self.transition_legs.pop(0)
                        else:self.recovery.hold('gait_transition_no_foothold')
                    elif leg and state.contacts.get(leg,False) and len(points)>=4:
                        # Cannot lift with required margin right now, but foot is already
                        # planted; skip stationary re-centering so forward gait can proceed.
                        self.transition_legs.pop(0)
                else:
                    self.scheduler.mode=self.transition_target;self.scheduler.requested=self.transition_target
                    self.scheduler.index=0;self.scheduler.due=self.scheduler.clock+.1;self.scheduler.switches+=1
                    self.transition_target=None;self.transitioning=False
        else:group=self.scheduler.update(dt,moving and enabled,self.swings,allowed)

        if self.wait_reason=='no_safe_foothold':
            self.no_foothold_time+=dt
            if self.no_foothold_time>=2*self.scheduler.period:
                self.recovery.hold('no_safe_foothold_two_cycles')
                self.no_foothold_time=0.
        elif group or not moving:self.no_foothold_time=0.

        if moving and not group and not self.swings and self.scheduler.clock>=self.scheduler.due and self.wait_reason:
            self.body.position,self.body.rpy=previous_pose
            self.body.velocity=[0.,0.,0.]
            if self.wait_reason=='support_margin':
                try:
                    offset=[state.com[i]-state.position[i] for i in range(2)]
                    target=pending_margin_target or support_point(convex_hull(pending_support),[self.body.position[i]+offset[i] for i in range(2)],self.cfg['support_margin']+.003)
                    target=[target[i]-offset[i] for i in range(2)]
                    for i in range(2):self.body.position[i]+=max(-.018*dt,min(.018*dt,target[i]-self.body.position[i]))
                except ValueError:self.recovery.hold('support_polygon_infeasible')
        for leg in group:
            p=proposals[leg]
            self.force_bias[leg]=0.
            self.swings[leg]=Swing(state.feet[leg] if self.terrain else self.feet[leg],p['point'],max(self.scheduler.period*(1-self.scheduler.beta),p.get('duration',0)),p['lift'],p['normal'])
            if self.terrain:self.feet[leg]=state.feet[leg][:]
        if self.recovery.state=='WALK' and self.blocked and not self.swings:
            self.blocked=''
        self.phase='action' if self.action.active and self.action.name not in self.action.MISSIONS else ('swing' if self.swings else ('blocked' if not enabled else ('shift' if moving else 'stand')))
        try:
            tasks={k:[p[0],p[1],p[2]-(0. if k in self.swings else self.force_bias[k])] for k,p in self.feet.items()}
            for leg,(start,anchor,elapsed,duration) in self.settling.items():
                blend=quintic(elapsed/duration)
                tasks[leg]=[start[i]+(anchor[i]-start[i])*blend for i in range(3)]
                tasks[leg][2]-=.0015*blend+self.force_bias[leg]
            targets,ankles=self.body.solve(tasks,self.normals,suspensions,(state.position,state.rpy) if self.terrain else None,self.swings)
            self.last_good,self.last_ankles=targets,ankles
        except ValueError as error:
            self.recovery.hold('workspace: '+str(error))
            self.blocked='workspace'
            # Roll back body motion; leave established stance anchors intact.
            self.body.position,self.body.rpy=previous_pose
            self.body.velocity=[0.,0.,0.]
            if self.last_good is None:raise
        if self.speed_stop_started is not None:
            if (not self.swings and all(state.contacts.values())) or now-self.speed_stop_started>=2.:
                self.recovery.state='SAFE_STOP'
                self.recovery.reason=('speed_tracking_two_cycles' if not self.swings and all(state.contacts.values())
                                      else 'speed_stop_touchdown_timeout')
        # Cadence accounting: how much of a half cycle the swing + handover eat.
        self.timing={'period':self.scheduler.period,'period_scale':self.scheduler.period_scale,
                     'stride_cap':getattr(self,'stride_period_scale',1.),
                     'swing':max((s.duration for s in self.swings.values()),default=0.),
                     'settling':max((d-e for _,_,e,d in self.settling.values()),default=0.),
                     'due_delta':max(0.,self.scheduler.due-self.scheduler.clock),
                     'half_cycle':self.scheduler.period/2.}
        return self.last_good,self.last_ankles

    def map_ground_calibrated(self,state):
        """Ground height at the body, calibrated against the stance feet.

        The depth mast sits ahead of the body, so on an ascent the cells "under" the body
        are really samples of higher ground ahead. The rear band is already traversed
        ground, so extrapolating it forward with the measured near/far gradient gives a
        body height that does not inherit that bias.
        """
        cells=self.grid.cells
        if len(cells)<40:return None
        res=self.grid.resolution
        px,py=self.body.position[0],self.body.position[1]
        near=[];nf=[];nr=[];ff=[];fr=[]
        for (kx,ky),cell in cells.items():
            if cell[4] is not None:continue
            x,y=kx*res,ky*res
            if abs(y-py)>.14:continue
            dx=x-px
            if abs(dx)<=.14:near.append(cell[0])
            elif .12<dx<.34:nf.append(cell[0])
            elif -.34<dx<-.12:nr.append(cell[0])
            elif .40<dx<.64:ff.append(cell[0])
            elif -.64<dx<-.40:fr.append(cell[0])
        if len(near)<12 or max(near)-min(near)>.008:return None
        base=median(near)
        if min(len(nf),len(nr),len(ff),len(fr))>=6:
            gn=(median(nf)-median(nr))/.46
            gf=(median(ff)-median(fr))/.48
            if gn*gf>0 and .45<=gn/gf<=2.2 and abs(.5*(gn+gf))>=.03:
                # Rear band centre sits ~0.23 m behind the body.
                base=median(nr)+.5*(gn+gf)*.23
        deltas=[]
        for leg in LEGS:
            if not state.contacts[leg] or leg in self.swings:continue
            fx,fy=state.feet[leg][0],state.feet[leg][1]
            cell=cells.get((round(fx/res),round(fy/res)))
            if cell is None or cell[4] is not None:continue
            deltas.append(state.feet[leg][2]-cell[0])
        if len(deltas)<3:return base
        return base+median(deltas)

    @staticmethod
    def support_normal(points):
        if len(points)<3:return None
        center=[sum(p[i] for p in points)/len(points) for i in range(3)]
        xx=xy=yy=xz=yz=0.
        for p in points:
            x,y,z=[p[i]-center[i] for i in range(3)]
            xx+=x*x;xy+=x*y;yy+=y*y;xz+=x*z;yz+=y*z
        determinant=xx*yy-xy*xy
        if determinant<1e-8:return None
        a,b=(xz*yy-yz*xy)/determinant,(yz*xx-xz*xy)/determinant
        length=math.sqrt(1+a*a+b*b)
        return [-a/length,-b/length,1/length]
