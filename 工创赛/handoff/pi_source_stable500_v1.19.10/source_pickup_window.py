"""Two fresh target-only stopped frames; forecasts never issue actions.

State2 supports alignment. A new stopped pose restarts target stability.
Motion, a new item/run, link expiry or a camera worker change clears history.
Metadata proves host read order, not exposure time or zero USB backlog.
"""
import math
import numpy as np
from initial_rotation import InitialRotation


# 用户可调：仅本原料区首件视觉净转角门槛；其他InitialRotation调用仍默认120度。
FIRST_PICK_ROTATION_DEG = 30.0


class SourcePickupWindow:
    def __init__(self, trigger, orbit_config, first_rotation_deg=FIRST_PICK_ROTATION_DEG):
        self.trigger = trigger
        self.rotation = InitialRotation(orbit_config, required_deg=first_rotation_deg)
        self.rotation_run = None
        self.rotation_binding = None
        self.status = None
        self.motion_seen = False
        self.moving_frames = 0
        self.moving_direction = 0
        self.motion_previous = None
        self.release_reason = 'not_ready'
        self.forecast_previous = None
        self.forecast_direction = 0
        self.forecast_targets = np.asarray(orbit_config['target_tool_points_px'], dtype=float)
        self.forecast = None
        self.revision = 0
        self.invalidate('not_observing')

    def invalidate(self, reason='inactive'):
        self.context = self.pose = self.epoch = None
        self.generation = self.last_sequence = self.last_stamp = None
        self.consumed_sequence = None
        self.accepted = False
        self.reason = reason
        self.trigger.reset()
        self.forecast_previous = None
        self._break_motion_link()
        self.rotation_binding = None
        self.revision += 1

    def _break_motion_link(self):
        self.rotation.previous = None
        self.stable_since=None
        self.phase_previous=None
        self.motion_previous = None
        self.moving_frames = 0
        self.moving_direction = 0

    def reset_first_observation(self):
        self.rotation.reset()
        self.rotation_run = None
        self.motion_seen = False
        self._break_motion_link()
        self.release_reason = 'not_ready'
        self.forecast_previous = None
        self.forecast_direction = 0
        self.forecast = None
        self.phase_previous=None
        self.stop_since=None
        self.stable_since=None
        self.stable_region=None
        self.angle_met_at=None
        self.beep_seen=False
        self.rotation_before_beep=False
        self.wait_new_motion=False
        self.current_speed=None
        self.omega=None
        self.rearm_frames=0
        self.rearm_direction=0

    def receive(self, status, received, link_was_expired=False):
        old = self.status
        if self.rotation_run != status['run']:
            self.reset_first_observation(); self.rotation_run = status['run']
            self.rotation_binding = None
        elif self.pose is not None and self.pose != status['pose']:
            # Chassis stop publishes a new pose: count two new frames there.
            self.invalidate('new_pose')
        self.status = dict(status)
        if status.get('beep_started') and not getattr(self,'beep_seen',False):
            self.beep_seen=True
            beep_at=received-status.get('beep_age_ms',0)/1000.
            self.rotation_before_beep=(getattr(self,'angle_met_at',None) is not None
                                       and self.angle_met_at<=beep_at)
        if status['state'] not in (2, 4, 5, 6) or status['item'] >= 3:
            self.invalidate('motion_or_inactive')
            return
        key = (status['run'], status['item'])
        new_station = status['state'] == 2 and (old is None or
            old['state'] != 2 or self.pose != status['pose'])
        if self.context != key or link_was_expired or new_station:
            self.invalidate('new_stationary_window')
            self.context, self.epoch = key, received
        self.pose = status['pose']

    def frame(self, metadata, now):
        self.accepted = False
        if self.context is None:
            return False
        try:
            gen, seq, stamp = metadata['generation'], metadata['sequence'], metadata['completed']
            if (gen is None or type(seq) is not int or seq < 1 or
                not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or
                not math.isfinite(now) or stamp > now or now-stamp > .200):
                raise ValueError('unknown or stale capture')
        except (KeyError, TypeError, ValueError):
            self.trigger.reset(); self.reason = 'unknown_or_stale_capture'
            self._break_motion_link()
            return False
        if self.generation is not None and gen != self.generation:
            self.trigger.reset()
            self.last_sequence = self.last_stamp = self.consumed_sequence = None
            self._break_motion_link(); self.rotation_binding = None
            self.revision += 1
        self.generation = gen
        if stamp <= self.epoch:
            self.reason = 'read_before_stationary_window'
            return False
        if self.last_sequence is None:
            self.last_sequence, self.last_stamp = seq, stamp
            self.reason = 'first_post_window_read_discarded'
            return False
        if seq <= self.last_sequence or stamp <= self.last_stamp:
            self.reason = 'duplicate_or_out_of_order_capture'
            self._break_motion_link()
            return False
        self.last_sequence, self.last_stamp = seq, stamp
        self.accepted = True; self.reason = 'fresh_stationary_window_frame'
        return True

    def observe(self, detection, timestamp, target, remaining):
        if not self.accepted or self.consumed_sequence == self.last_sequence:
            return None
        self.consumed_sequence = self.last_sequence
        if not isinstance(timestamp,(int,float)) or not math.isfinite(timestamp):
            self.trigger.reset(); self._break_motion_link(); self.stable_since=None
            return None
        first=self.status['item']==0
        if first and self.rotation_binding==self.revision:
            measured,opened=self.rotation.progress,self.rotation.opened
            previous=self.rotation.previous
            self.rotation.update(detection,timestamp,target)
            self._observe_motion(detection,timestamp,target,remaining)
            if self.rotation.previous is None:
                self.rotation.progress,self.rotation.opened=measured,opened
            if self.rotation.opened and self.motion_seen and self.angle_met_at is None:
                self.angle_met_at=timestamp
        self._motion_clock(detection,timestamp,target)
        self._precompute_next(detection,timestamp,target,remaining)
        candidate=self.trigger.update(detection,timestamp,target,remaining)
        if self.status['state']!=6:
            self.stable_since=None;self.stable_region=None
            return None
        if candidate is None:
            self.stable_since=None;self.stable_region=None
            self.release_reason='waiting_fresh_target_stop_in_box'
            return None
        region=candidate['region']
        if self.stable_since is None or self.stable_region!=region:
            self.stable_since=self.trigger.history[0][0];self.stable_region=region
        stable_ms=max(0,int(round((timestamp-self.stable_since)*1000)))
        stop_age=max(0,int(round((timestamp-self.stop_since)*1000))) if self.stop_since is not None else 0
        if first and stop_age>1500:
            self.wait_new_motion=True
        if first and self.wait_new_motion:
            self.release_reason='stop_older_than_1500ms_wait_new_rotation'
            return None
        gate=1 if stable_ms>=500 else 2 if (self.rotation_before_beep and self.status.get('beep_started')) else 0
        if first and not gate:
            self.release_reason='waiting_500ms_or_prebeep_30deg'
            return None
        self.release_reason='stable_500ms' if gate==1 else 'observed_prebeep_30deg_stopped' if gate==2 else 'later_piece_fresh_stop'
        candidate.update(release_reason=self.release_reason,first_gate=gate,
            stable_ms=stable_ms,stop_age_ms=stop_age,
            observed_rotation_mdeg=min(360000,int(round(abs(math.degrees(self.rotation.progress))*1000))),
            stop_deadline_s=(self.stop_since+1.5 if self.stop_since is not None else timestamp+1.5),
            observed_motion=self.motion_seen,observed_rotation_target_met=self.rotation.opened)
        return candidate

    def _motion_clock(self,detection,timestamp,target):
        rows=[r for r in detection.get('regions',[]) if r['color_id']==target]
        old=self.phase_previous;self.phase_previous=None;self.current_speed=None
        if not detection.get('calibrated') or len(rows)!=1:
            self.stable_since=None;return
        point=np.asarray([rows[0]['center_x_px'],rows[0]['center_y_px']],dtype=float)
        q=self.rotation.whitening@(point-self.rotation.center)
        if not np.isfinite(q).all() or not np.any(q):return
        angle=math.atan2(float(q[1]),float(q[0]))
        self.phase_previous=(timestamp,angle,point)
        if old is None:return
        dt=timestamp-old[0]
        if not self.trigger.config['motion']['minimum_frame_interval_s']<=dt<=self.rotation.max_interval:
            self.stable_since=None;return
        delta=math.atan2(math.sin(angle-old[1]),math.cos(angle-old[1]))
        angular_speed=delta/dt
        speed=abs(delta)*float(np.linalg.norm(point-self.rotation.center))/dt
        self.current_speed=speed
        if speed>self.trigger.config['motion']['moving_speed_px_s']:
            self.omega=angular_speed;self.forecast_direction=1 if delta>0 else -1
            self.stop_since=None;self.stable_since=None;self.stable_region=None
            direction=1 if delta>0 else -1
            self.rearm_frames=self.rearm_frames+1 if direction==self.rearm_direction else 1
            self.rearm_direction=direction
            if self.rearm_frames>=max(2,int(self.trigger.config['motion']['required_moving_frames'])):
                self.wait_new_motion=False
        elif speed<=self.trigger.config['motion']['near_stop_speed_px_s']:
            self.rearm_frames=0;self.rearm_direction=0
            if self.stop_since is None:self.stop_since=old[0]
        else:
            self.stable_since=None

    def _precompute_next(self,detection,timestamp,target,remaining):
        # Forecast crossings using measured direction/speed, never a fixed120deg stop.
        self.forecast=None
        if self.omega is None or not math.isfinite(self.omega) or abs(self.omega)<1e-8:return
        rows=[r for r in detection.get('regions',[]) if r['color_id']==target]
        if len(rows)!=1:return
        p=np.asarray([rows[0]['center_x_px'],rows[0]['center_y_px']],dtype=float)
        q=self.rotation.whitening@(p-self.rotation.center)
        ref=(self.rotation.whitening@(self.forecast_targets-self.rotation.center).T).T
        if not np.isfinite(q).all() or not np.isfinite(ref).all():return
        phase=math.atan2(float(q[1]),float(q[0]));angles=np.arctan2(ref[:,1],ref[:,0])
        travel=((angles-phase) if self.omega>0 else (phase-angles))%(2*math.pi)
        eta=travel/abs(self.omega);region=int(np.argmin(eta))
        self.forecast=dict(next_color=target,region=('left','right','down')[region],
            region_index=region,eta_ms=int(round(float(eta[region])*1000)),
            angular_speed_deg_s=math.degrees(self.omega),direction=1 if self.omega>0 else -1,
            crossing_only=True,stop_time_unknown=True,computation_only=True,action_allowed=False)

    def _observe_motion(self,detection,timestamp,target,remaining):
        previous, self.motion_previous = self.motion_previous, None
        if self.motion_seen:return
        motion = self.trigger.config['motion']
        try:
            threshold=float(motion['moving_speed_px_s'])
            near_stop=float(motion['near_stop_speed_px_s'])
            configured_required=int(motion['required_moving_frames'])
            if (not math.isfinite(threshold) or not math.isfinite(near_stop)
                    or threshold<=near_stop or near_stop<=0 or configured_required<1):
                raise ValueError('invalid motion witness config')
            # Existing loader accepts integer-coercible values and historically
            # allows1. A lone displacement cannot satisfy actual-motion witness.
            required=max(2,configured_required)
            regions=detection['regions'];colors=[r['color_id'] for r in regions]
            if (not detection.get('calibrated') or len(colors)!=len(set(colors))
                    or not set(colors).issubset(remaining) or colors.count(target)!=1):
                raise ValueError('no unique fresh phase')
            item=regions[colors.index(target)]
            point=(float(item['center_x_px']),float(item['center_y_px']))
            if not all(math.isfinite(x) for x in point):raise ValueError('nonfinite point')
            q=self.rotation.whitening @ (np.asarray(point)-self.rotation.center)
            if not np.isfinite(q).all() or not np.any(q):raise ValueError('unknown phase')
            phase=math.atan2(float(q[1]),float(q[0]))
            self.motion_previous=(timestamp,phase,point)
            if previous is None:raise ValueError('no continuous link')
            dt=timestamp-previous[0]
            if not motion['minimum_frame_interval_s']<=dt<=min(
                    self.rotation.max_interval,motion['maximum_frame_interval_s']):
                raise ValueError('phase interval outside witness window')
            delta=math.atan2(math.sin(phase-previous[1]),math.cos(phase-previous[1]))
            radius=math.dist(point,tuple(self.rotation.center))
            # Radial jitter is not rotation. Both actual center displacement
            # and angular travel must exceed the existing moving-speed limit.
            speed=min(math.dist(point,previous[2]),abs(delta)*radius)/dt
            direction=1 if delta>0 else -1 if delta<0 else 0
            if speed<threshold or not direction:raise ValueError('no sustained angular motion')
            self.moving_frames=self.moving_frames+1 if direction==self.moving_direction else 1
            self.moving_direction=direction
            self.motion_seen=self.moving_frames>=required
        except (KeyError,TypeError,ValueError,OverflowError):
            self.moving_frames=0;self.moving_direction=0

    def bind_rim(self, center):
        if self.context is None or self.rotation_binding == self.revision:
            return
        measured, opened = self.rotation.progress, self.rotation.opened
        self.rotation.register_rim(center)
        self.rotation.progress, self.rotation.opened = measured, opened
        self.motion_previous = None
        self.rotation_binding = self.revision

    def rotation_diagnostic(self):
        first = self.status is not None and self.status['item'] == 0
        return dict(ready=self.release_reason in ('stable_500ms','observed_prebeep_30deg_stopped','later_piece_fresh_stop'),
                    rotation_gate_enabled=first,
                    observed_net_deg=math.degrees(self.rotation.progress),
                    required_deg=self.rotation.required_deg if first else 0,
                    observed_motion=self.motion_seen if first else None,
                    sustained_motion_required_for_first=False,
                    actual_motion_required_for_early_stop=True,
                    before_beep_30deg=self.rotation_before_beep,
                    wait_new_motion=self.wait_new_motion,
                    moving_witness_frames=self.moving_frames if first else 0,
                    release_reason=self.release_reason,
                    prediction_computation_only=True,
                    initial_branch='observed_first_rotation' if first else 'later_pick_no_rotation_wait')

    def diagnostic(self):
        return dict(context=self.context, pose=self.pose, revision=self.revision,
                    accepted=self.accepted, reason=self.reason,
                    continuous_stable_ms=(max(0,int((self.last_stamp-self.stable_since)*1000)) if self.last_stamp is not None and self.stable_since is not None else 0),
                    stop_age_ms=(max(0,int((self.last_stamp-self.stop_since)*1000)) if self.last_stamp is not None and self.stop_since is not None else None),
                    required_frames=self.trigger.required_frames,
                    stable_frames=len(self.trigger.history), first_rotation=self.rotation_diagnostic(),
                    next_pick_forecast=self.forecast,
                    action_allowed=self.status is not None and self.status['state'] == 6,
                    exposure_timestamp_verified=False)
