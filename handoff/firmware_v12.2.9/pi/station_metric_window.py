"""Static XY observations for station alignment."""
from collections import deque
from dataclasses import replace
from itertools import combinations
from statistics import median
import math

FRAME_MAX_AGE_MS=160
XY_SPREAD_MM=2.0
STACK_FRAME_MAX_AGE_MS=200
STACK_XY_SPREAD_MM=3.0
YAW_SPREAD_DEG=.2
JUMP_MM=30.
JUMP_DEG=5.
MISSING=0xffffffff


def make_pipeline(constructor,config,size,trial_reuse):
    """Support both archived adapters; never claim a missing reuse feature."""
    import inspect
    if len(inspect.signature(constructor).parameters)>=3:
        return constructor(config,size,trial_reuse)
    if trial_reuse:raise ValueError('This detector version has no rough-profile reuse support; verify storage calibration')
    return constructor(config,size)


def reacquire_stack(pipe,raw_frame,result,context):
    """Reuse full-frame three-ring geometry to seed an uncalibrated search.

    The calibrated target/matrix, persistent ROI and all quality limits stay
    unchanged. A calibrated search already has its own full-frame relocation.
    No visible/valid three-ring evidence means no invented center or success.
    """
    if result is not None and result.detected:return result
    if not getattr(pipe,'ground_outer_rings',False):return result
    if getattr(pipe.base.stack,'search_calibration',None) is not None:return result
    if getattr(pipe,'_v43_reacquire_context',None)==context:return result
    pipe._v43_reacquire_context=context;pipe.reacquisition_status='FULL_FRAME_SEARCH'
    image=pipe.base.corrected(raw_frame)
    pipe.ring_detector.reset();rings=pipe.ring_detector.detect(image)
    if not rings.detected or not getattr(pipe.ring_detector,'_samples',()):
        pipe.reacquisition_status='FULL_FRAME_NOT_FOUND';return result
    # A search origin is not a new placement target or physical calibration.
    from stacked_ring_detector import StackedRingDetector
    reference=replace(pipe.base.ring,reference_centers_px=tuple(rings.centers_px))
    candidate=StackedRingDetector(pipe.base.stack,reference)
    candidate.set_camera_geometry(pipe.base.signature);found=candidate.detect(image)
    if not found.detected:
        pipe.reacquisition_status='LONG_EDGES_NOT_FOUND';return result
    pipe.stack_detector=candidate;pipe.detector=candidate
    pipe.reacquisition_status='RELOCATED_WAITING_FRESH_STABILITY'
    return found


def line_delta(a,b):
    return (a-b+90)%180-90


class MetricWindow:
    def __init__(self,relaxed_stack=False):
        self.relaxed_stack=relaxed_stack
        self.max_age_ms=STACK_FRAME_MAX_AGE_MS if relaxed_stack else FRAME_MAX_AGE_MS
        self.xy_spread_mm=STACK_XY_SPREAD_MM if relaxed_stack else XY_SPREAD_MM
        self.context=None;self.samples=deque(maxlen=2 if relaxed_stack else 3);self.last_frame=None
        self.last_accepted=None

    def reset(self,context=None):
        self.context=context;self.samples.clear();self.last_frame=None;self.last_accepted=None

    def push(self,context,frame_id,captured,now,metric,centers,yaw,original_stable,heading=None):
        if context!=self.context:self.reset(context)
        result={'ready':False,'reason':3,'xy_spread_um':MISSING,'yaw_spread_mdeg':MISSING,
                'samples':len(self.samples),'window_ms':0.,'frame_id':frame_id}
        if frame_id is None or (self.last_frame is not None and frame_id<=self.last_frame):
            self.samples.clear();result['reason']=2;return result
        self.last_frame=frame_id
        result.update(raw_metric_mm_deg=list(map(float,metric)),acquisition_lower_bound_s=captured,host_observed_s=now)
        if not all(math.isfinite(float(v)) for v in (*metric,yaw,captured,now)):
            self.samples.clear();result['reason']=8;return result
        if captured>now or (now-captured)*1000>self.max_age_ms:
            self.samples.clear();result['reason']=4;return result
        if self.last_accepted is not None:
            old=self.last_accepted
            if math.hypot(metric[0]-old[0],metric[1]-old[1])>JUMP_MM:
                # A completed body correction can legitimately move the target
                # more than JUMP_MM from the last accepted observation. Reject
                # this frame, but also discard the stale anchor; otherwise every
                # later frame is compared with the same old pose and reason 7
                # becomes a permanent lockout. A new full stable window is still
                # required before metric readiness can return.
                self.samples.clear()
                self.last_accepted=None
                result['samples']=0
                result['reason']=7
                result['jump_rearmed']=True
                return result
        self.samples.append((tuple(map(float,metric)),tuple(tuple(map(float,c)) for c in centers),
                             float(yaw),captured,heading))
        result['samples']=len(self.samples)
        if len(self.samples)<self.samples.maxlen:return result
        xy=max(math.hypot(a[0][0]-b[0][0],a[0][1]-b[0][1]) for a,b in combinations(self.samples,2))
        ref=self.samples[0][0][2];angles=[ref+line_delta(x[0][2],ref) for x in self.samples]
        angular=max(angles)-min(angles)
        result.update(xy_spread_um=math.ceil(xy*1000-1e-9),yaw_spread_mdeg=math.ceil(angular*1000-1e-9),
                      window_ms=(self.samples[-1][3]-self.samples[0][3])*1000)
        if not original_stable or xy>self.xy_spread_mm+1e-9:return result
        median_centers=tuple(tuple(median(x[1][i][j] for x in self.samples) for j in range(2)) for i in range(3))
        ref=self.samples[0][2];median_yaw=median(ref+line_delta(x[2],ref) for x in self.samples)
        self.last_accepted=(median(x[0][0] for x in self.samples),median(x[0][1] for x in self.samples),median(angles))
        result.update(ready=True,reason=0,centers=median_centers,yaw=median_yaw)
        turns=[sample[4] for sample in self.samples]
        if all(turn is not None and math.isfinite(turn) for turn in turns):
            if max(turns)-min(turns)<=YAW_SPREAD_DEG+1e-9:
                result['edge_turn_mdeg']=round(1000*median(turns))
        return result


def record_failure(ui,info):
    if not hasattr(ui,'metric_failure_counts'):ui.metric_failure_counts={}
    reason=int(info['reason'])
    if reason:ui.metric_failure_counts[reason]=ui.metric_failure_counts.get(reason,0)+1
    info['failure_counts']=dict(ui.metric_failure_counts)
    return info


def observe(ui,status,metadata,eligible,result,now,relaxed_stack=False):
    """Use raw validated geometry, never medians-of-already-filtered centers."""
    if not hasattr(ui,'metric_window') or ui.metric_window.relaxed_stack!=relaxed_stack:
        ui.metric_window=MetricWindow(relaxed_stack)
    info={'ready':False,'reason':5,'xy_spread_um':MISSING,'yaw_spread_mdeg':MISSING,'samples':0,'window_ms':0.}
    if not eligible:
        ui.metric_window.reset();return result,record_failure(ui,info)
    if result is None or not result.detected:
        ui.metric_window.samples.clear();info['reason']=1;return result,record_failure(ui,info)
    raw=getattr(ui.pipe.detector,'_samples',())
    if not raw:
        ui.metric_window.samples.clear();info['reason']=8;return result,record_failure(ui,info)
    raw=raw[-1]
    centers=raw['centers'];yaw=float(raw['yaw']);pipe=ui.pipe
    from stage3 import angle_error_in_plane
    import numpy as np
    if hasattr(pipe,'affine'):
        affine=pipe.affine;target=pipe.target;reference=pipe.target_yaw
    else:
        affine=np.asarray(pipe.profile['image_to_station_affine']);target=pipe.profile['reference']['centers_px'][1]
        reference=pipe.profile['reference']['yaw_deg']
    xy=affine@(np.asarray(centers[1])-np.asarray(target))
    yaw_error=angle_error_in_plane(affine,yaw,reference)
    context=(status.run,status.pose,status.state,metadata.get('generation') if metadata else None)
    heading=pipe.heading_correction(yaw) if hasattr(pipe,'heading_correction') else None
    info=ui.metric_window.push(context,metadata.get('sequence') if metadata else None,
        ui.acquired_after,now,(xy[0],xy[1],yaw_error),centers,yaw,result.stable,heading)
    if info['ready']:result=replace(result,centers_px=info['centers'],station_yaw_deg=info['yaw'],stable=True)
    return result,record_failure(ui,info)


def extend_wire(wire,info,frame_max_age_ms=FRAME_MAX_AGE_MS):
    """O31 optional quality tail; age is relative, includes a UART wire budget.

    The serialization allowance is a model at115200/8N1, not a measured latency.
    It does not certify sensor exposure timestamps or USB/driver queue delays.
    """
    if wire is None:return None
    from protocol import decode,frame
    fields=decode(wire)
    if fields[0]!='O31' or len(fields)!=11:raise ValueError('Unexpected O31 prefix')
    reason=int(info.get('reason',8));tail=[int(info.get('xy_spread_um',MISSING)),int(info.get('yaw_spread_mdeg',MISSING)),reason]
    base_age=int(fields[10]);wire_ms=0
    edge_turn=info.get('edge_turn_mdeg')
    heading_tail=[edge_turn] if fields[4]=='1' and reason==0 and edge_turn is not None else []
    for _ in range(3):
        fields[10]=str(base_age+wire_ms)
        packet=frame([*fields,*tail,*heading_tail]);wire_ms=math.ceil(len(packet)*10*1000/115200)
    fields[10]=str(base_age+wire_ms)
    if int(fields[10])>frame_max_age_ms:
        fields[4]='0';fields[5:10]=['0']*5;tail[-1]=4;heading_tail=[]
    packet=frame([*fields,*tail,*heading_tail])
    if len(packet)>256:raise ValueError('O31 quality packet too long')
    return packet
