"""Two camera views driven by MCU status; UART TX contains observations only."""
import argparse
import hashlib
import json
import math
import numpy as np
import os
from pathlib import Path
import sys
import time
import signal

CODE=Path(os.environ.get('VISION_APP_CODE','/home/orangepi/p2-source-observer-20261106/vision_app/code'))
SOURCE_RIM_MAX_RMS_PX = 5.0

from pixel101 import load_refs, observation_fields, within

def native_center(body):
    # The legacy pickup predictor uses MATLAB coordinates. Wire pixels are zero-based.
    return [float(v)-1 for v in body['center_px']]

def alignment_wire(wire,body,ref,valid):
    from mcu_cycle_protocol import frame
    tag,*fields=wire.rstrip().split(b',')[:-1]
    fields=list(map(int,fields))
    header=observation_fields(*fields[:3],1,ref,native_center(body) if valid else None,fields[11])
    from pixel101 import timed_packet
    return timed_packet('OP3' if tag==b'OC3' else 'OP1',
                 header+tuple(fields[7:11]+fields[12:] if tag==b'OC3' else []))

def estimate_native(rim,source_frame,frame,profile,estimate):
    if rim is None:
        return estimate(frame,profile)
    from source_processing_1280 import to_calibrated,SCALE
    value=rim.detector.detect(source_frame)
    if not value.detected or not rim.detector.samples:
        raise ValueError(value.detail)
    # A successful fit is appended before the detector computes its rolling median.
    fit=rim.detector.samples[-1]
    raw=fit.fit_rms_px/SCALE
    return dict(center_px=(to_calibrated([fit.center_x_px,fit.center_y_px])+1).tolist(),
                radius_px=fit.radius_px/SCALE,stable=bool(value.stable),tracking_mode=value.tracking_mode,
                fit_rms_px=raw,raw_fit_rms_px=raw,median_fit_rms_px=value.fit_rms_px/SCALE)

STATES={0:'Ready',1:'Preparing',2:'Aligning',3:'Moving chassis',4:'Finishing alignment',
        5:'Alignment complete',6:'Finding next material',7:'Picking and placing',8:'Batch complete',9:'Stopped'}

def _crc16(data):
    crc=0xffff
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc=((crc << 1) ^ 0x1021) & 0xffff if crc & 0x8000 else (crc << 1) & 0xffff
    return crc

def boot_ready_ack(line):
    if len(line)>64:return None
    fields=line.rstrip(b'\r\n').split(b',')
    if len(fields)!=5 or fields[0]!=b'BR1' or not all(x.isdigit() for x in fields[1:4]):return None
    values=tuple(map(int,fields[1:4]))
    if (values[0] not in (1,2) or any(not 1<=v<=0xffffffff for v in values[1:])
            or any(str(v).encode('ascii')!=field for v,field in zip(values,fields[1:4]))
            or len(fields[4])!=4 or any(c not in b'0123456789ABCDEF' for c in fields[4])):return None
    payload=b'BR1,'+b','.join(fields[1:4])+b','
    try:received=int(fields[4],16)
    except ValueError:return None
    if received!=_crc16(payload):return None
    reply=b'BA1,'+b','.join(fields[1:4])+b','
    return reply+('%04X\r\n'%_crc16(reply)).encode('ascii')

def annotate_trial_record(record,station,response,rough_reuse):
    if not rough_reuse or station.mode not in (2,3,4):return record
    status=record.get('mcu_status') or {}
    record['alignment_reuse_source']='rough_storage_profile'
    record['alignment_reuse_unverified']=True
    record['alignment_stage_complete_unverified']=status.get('state')==5
    record['station_action_completion_confirmed']=False
    record['occupancy_unverified']=response is None
    return record

class LinkLost(Exception):
    pass


class VisionSerial:
    # Only exceptions from the port cross this boundary. Camera and file
    # errors must keep their own diagnostics.
    def __init__(self, port):
        self.port = port
        self.retry_at = 0.
        self.offline = False
        self.errors = (OSError,)
        try:
            import termios
            self.errors += (termios.error,)
        except ImportError:
            pass

    def close(self):
        try:
            self.port.close()
        except self.errors as exc:
            print('UART_CLOSE', repr(exc), flush=True)

    def failed(self, exc):
        self.close()
        if not self.offline:
            print('UART_DISCONNECTED', time.monotonic(), repr(exc), flush=True)
        self.offline = True
        self.retry_at = time.monotonic() + .2

    def connect(self):
        if self.port.is_open:
            return True
        if time.monotonic() < self.retry_at:
            return False
        try:
            self.port.open()
            self.port.reset_input_buffer()
        except self.errors as exc:
            self.failed(exc)
            return False
        if self.offline:
            print('UART_RECONNECTED', time.monotonic(), flush=True)
        self.offline = False
        return True

    def read_pending(self):
        try:
            return self.port.read(self.port.in_waiting)
        except self.errors as exc:
            self.failed(exc)
            raise LinkLost from exc

    def write(self, data):
        try:
            n = self.port.write(data)
            if n != len(data):
                raise OSError('UART short write')
            return n
        except self.errors as exc:
            self.failed(exc)
            raise LinkLost from exc


class VisionSamples:
    """One writer, no backlog. Keep a bounded set after sending observations."""
    def __init__(self,directory):
        self.directory=directory
        self.worker=None
        self.saved=set()
    def submit(self,station,image,record):
        import threading
        if self.worker and self.worker.is_alive():return
        phase=record.get('ring_phase')
        if phase is None:return
        name='vision-%s-%s-%s-%s'%(station.run,station.mode,phase,int(bool(record.get('v9_status'))))
        if name in self.saved or len(self.saved)>=24:return
        import cv2
        roi=record.get('ring_roi') or record.get('stack_roi')
        frame=image.copy()
        def save():
            try:
                if not cv2.imwrite(str(self.directory/(name+'.png')),frame):raise OSError(name)
                if roi:
                    x,y,u,v=roi
                    if not cv2.imwrite(str(self.directory/(name+'-roi.png')),frame[y:v,x:u]):raise OSError(name)
            except (OSError,cv2.error) as exc:
                print('VISION_SAMPLE_WRITE_FAILED',exc,flush=True)
        self.worker=threading.Thread(target=save,daemon=True)
        try:self.worker.start()
        except RuntimeError as exc:
            print('VISION_SAMPLE_THREAD_FAILED',exc,flush=True)
            return
        self.saved.add(name)
        record['sample_requested']=name

def warm_station(ui, station, frame, servo):
    from ring_fit import search
    from ring102 import detect
    ui.warm(tuple(frame.shape[1::-1]))
    if station.mode == 4:
        search(ui.pipe.base.corrected(frame),servo.refs['3']['spacing_px'],{})
    else:
        ui.pipe.select_ground_outer_rings(False)
        detect(ui.pipe.base.corrected(frame), 640)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage3-only',action='store_true')
    parser.add_argument('--full-map',action='store_true')
    parser.add_argument('--pixel-targets',type=Path,default=Path(__file__).with_name('pixel101.json'))
    parser.add_argument('--trial-reuse-rough-profile',action='store_true',
                        help='Explicitly use rough storage alignment values; all physical acceptance remains unverified')
    parser.add_argument('--storage-config',type=Path)
    parser.add_argument('--storage-observation-config',type=Path)
    parser.add_argument('--material-color-config',type=Path,default=CODE/'config/material_color_thresholds.json')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--camera-size',nargs=2,type=int,metavar=('WIDTH','HEIGHT'))
    parser.add_argument('--stage3-config',type=Path,default=Path(__file__).resolve().parent/'stage3_candidate/config/stage3.json')
    parser.add_argument('--body-profile',type=Path,required=True)
    parser.add_argument('--material-pickup-config',type=Path,required=True)
    parser.add_argument('--session-dir',type=Path,required=True)
    parser.add_argument('--observe-motion',action='store_true',help='Collect moving-disc evidence; no pickup observation packets')
    parser.add_argument('--study-stopped-pose',action='store_true',help='Camera study only at the operator-verified stopped observation pose')
    parser.add_argument('--continuous-pick',action='store_true')
    parser.add_argument('--prediction-config',type=Path)
    parser.add_argument('--preview-only',action='store_true',help='No observation transmission; leaves MCU waiting without fault or reset')
    parser.add_argument('--rim-detector-config',type=Path,required=True)
    parser.add_argument('--orbit-config',type=Path,required=True)
    args=parser.parse_args()
    if args.full_map and (args.stage3_only or args.storage_config is None or
                          args.storage_observation_config is None or args.observe_motion):
        parser.error('full map requires both storage profiles and competition observation mode')
    if args.trial_reuse_rough_profile and not args.full_map:
        parser.error('--trial-reuse-rough-profile requires --full-map')
    if args.study_stopped_pose and not args.observe_motion:parser.error('--study-stopped-pose requires --observe-motion')
    if args.continuous_pick and (args.prediction_config is None or args.observe_motion):parser.error('continuous pickup requires its validated timing config and excludes observation-only mode')
    def interrupted(signum,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    sys.path.insert(0,str(CODE))
    sys.path.insert(0,str(Path(__file__).resolve().parent))
    import cv2
    import serial
    import main as app
    from project_camera import DisabledSerialLink
    from source_body_registration import load_profile,estimate
    from latched_material_stream_20261115 import RemainingStopped
    from mcu_cycle_protocol import decode_status,observation,continuous_observation,gated_observation
    from continuous_turntable import rim_observation_valid
    from direct_frame_trigger_20261115 import DirectFrameTrigger
    from source_pickup_window import SourcePickupWindow
    from source_inferred_pickup import MissingColorPickup
    from source_processing_1280 import SourceProcessing,SourceRim1280
    processing=SourceProcessing()
    from observation_frame_epoch import ObservationFrameEpoch,camera_metadata
    from source_cycle_dashboard_20261115 import compose,draw_pickup_geometry
    from station_display import station_context,neutral,decorate
    app.TurntableSerialLink=app.DisabledSerialLink=DisabledSerialLink
    import commit_observe_unbounded_20261114 as capture
    profile=load_profile(args.body_profile);gate=RemainingStopped()
    timings={}
    if args.full_map:
        refs=load_refs(args.pixel_targets)
        src_ref=refs['1']
        if refs['4'] is None:
            print('STACK_REFERENCE_PENDING: no stack XY. MCU timeout remains active.',flush=True)
        from pixel101 import estimate_raw
        estimate=estimate_raw
        print('PIXEL_TARGETS',args.pixel_targets.resolve(),hashlib.sha256(args.pixel_targets.read_bytes()).hexdigest(),flush=True)
    rim=None
    if args.rim_detector_config is not None:
        from adaptive_source_rim_20261115 import AdaptiveSourceRim
        rim=SourceRim1280(profile,args.rim_detector_config)
    prediction_config=json.loads(args.prediction_config.read_text()) if args.prediction_config else None
    pickup_config=json.loads(args.material_pickup_config.read_text())
    orbit_config=json.loads(args.orbit_config.read_text())
    predictor=None
    direct=DirectFrameTrigger(pickup_config, required_frames=3)
    pickup_window=SourcePickupWindow(direct,orbit_config)
    missing_color=MissingColorPickup(pickup_config)
    frame_epoch=ObservationFrameEpoch();epoch_revision=frame_epoch.revision
    from region_desktop import RegionDesktop
    region_ui=RegionDesktop(args.stage3_config)
    if args.full_map:
        from protocol import parse_status
        from vision_station import Station, StationGate, BootBoundary
        from storage_observation import StorageObservation
        from 颜色标定 import load_color_config
        station_gate=StationGate()
        boot_boundary=BootBoundary()
        storage_ui=RegionDesktop(args.storage_config,heading_reference=args.stage3_config)
        from align9 import Servo
        from ring_control901 import control_frame,preview_frame
        servo9=Servo(load_color_config(args.material_color_config),refs)
        samples=VisionSamples(args.session_dir)
        storage=StorageObservation(args.storage_observation_config,
                                   load_color_config(args.material_color_config))
        for ui in (region_ui,storage_ui):
            doc=json.loads(Path(ui.config).read_text())
            ui.warm((doc['camera']['width'],doc['camera']['height']),
                    trial_reuse_rough_profile=bool(args.trial_reuse_rough_profile and ui is storage_ui))
        if args.trial_reuse_rough_profile and not storage_ui.pipe.alignment_reuse_unverified:
            parser.error('--trial-reuse-rough-profile requires unverified rough-station seed values')
    if args.stage3_only:region_ui.region='stage3'
    current_run=None
    link=serial.Serial();link.port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
    link.baudrate=115200;link.timeout=0;link.write_timeout=.2;link.dtr=link.rts=False
    link=VisionSerial(link)
    link.connect()
    status=None;received=0.;buffer=b'';context=None;frame_count=0;sequence=0;last_sent=0.;packets=0
    source_wire_context=None;source_station_identity=None
    last_callback=None
    window='比赛视觉';window_ready=False
    if not args.headless:cv2.namedWindow(window,cv2.WINDOW_NORMAL|cv2.WINDOW_KEEPRATIO)

    def show(title,views):
        nonlocal window_ready
        if args.headless:return
        # Stable native handle; mode/state updates belong inside the canvas.
        if args.full_map:
            station=station_gate.station
            envelope_fresh=(station is not None and station_gate.last_envelope_at is not None and
                            0<=time.monotonic()-station_gate.last_envelope_at<=.5)
            transit_fresh=envelope_fresh and station.mode==0
            fresh=station_gate.active(time.monotonic()) or transit_fresh
            ui_status=(status if station is not None and station.mode==1 else
                       region_ui.session.status if station is not None and station.mode==2 else
                       storage_ui.session.status)
            title,detail=station_context(station,fresh,ui_status)
            if envelope_fresh and station.mode!=0 and not fresh and station_gate.last_status_at is None:
                title='等待工位状态配对 · 识别暂停'
                detail='等待同任务、同姿态的 SC2 / S31；不沿用旧动作'
            views=decorate(views,title,detail)
        elif views.shape[:2] != (400,960):
            views=neutral(views)
        cv2.imshow(window,views)
        if not window_ready:
            cv2.resizeWindow(window,960,400);cv2.moveWindow(window,20,70);window_ready=True
        if cv2.waitKey(1)&255 in (27,ord('q'),ord('Q')):raise KeyboardInterrupt

    def mark(station,event,at):
        key=(station.run,station.request,station.mode)
        if event=='announce':timings.setdefault(key,dict(start=at))
        data=timings.get(key)
        if data is None:return
        label=(station.pose,event)
        if label in data:return
        data[label]=at
        if event=='paired':data.setdefault('paired',at)
        if event=='frame':data.setdefault('frame',at)
        def elapsed(t0):
            return None if t0 is None else round(1000*(at-t0))
        def duration(a,b):
            return None if a is None or b is None else round(1000*(b-a))
        print('PIXEL_TIMING '+json.dumps(dict(run=station.run,mode=station.mode,pose=station.pose,
              event=event,monotonic_s=at,since_announce_ms=elapsed(data['start']),
              since_paired_ms=elapsed(data.get('paired')),
              pair_ms=duration(data['start'],data.get('paired')),
              mode_ready_ms=duration(data['start'],data.get('frame')),
              pose_to_frame_ms=duration(data.get((station.pose,'paired')),data.get((station.pose,'frame'))),
              recognition_ms=duration(data.get((station.pose,'frame')),data.get((station.pose,'valid'))))),flush=True)

    def first_valid(at):
        if station_gate.first_valid:return
        station_gate.first_valid=True
        station=station_gate.station
        print('STATION_FIRST_VALID '+json.dumps(dict(run=station.run,request=station.request,
              batch=station.batch,mode=station.mode,pose=station.pose,
              host_frame_delay_ms=round((at-station_gate.activated_at)*1000))),flush=True)

    def send_source_alignment(status, body, valid, observed, fit_started, fit_finished, prediction):
        nonlocal sequence, last_sent, packets
        send_started = time.monotonic()
        if (args.preview_only or not station_gate.active(send_started)
                or send_started - last_sent < .04 or send_started < observed):
            return None
        age_ms = math.ceil((send_started - observed) * 1000)
        right=forward=error=0
        sequence += 1
        valid = valid and age_ms <= 500
        # Combined pickup keeps the tighter pickup age limit.
        combined = (valid and within(native_center(body),src_ref) and status['item']==0 and prediction is not None
                    and not args.observe_motion and age_ms<=160)
        if combined:
            wire = gated_observation(status['run'],status['pose'],sequence,True,
                prediction['colors'],age_ms,prediction['target_color'],prediction['start_delay_ms'],
                prediction['first_gate'],prediction['stable_ms'],prediction['stop_age_ms'],
                prediction['observed_rotation_mdeg'],alignment=(right,forward,error))
        else:
            wire = observation(status['run'], status['pose'], sequence, valid,
                               right, forward, error, False, (0, 0, 0), age_ms)
        wire=alignment_wire(wire,body,src_ref,valid)
        age_ms=int(wire.split(b',')[12])
        valid=valid and age_ms<=500
        if link.write(wire) != len(wire):
            raise OSError('Observation UART short write')
        last_sent = time.monotonic()
        packets += 1
        if valid:
            mark(station_gate.station,'valid',last_sent)
            first_valid(last_sent)
        return dict(run=status['run'], pose=status['pose'], sequence=sequence,
                    valid=valid, combined_pick=combined, wire=wire.decode("ascii").strip(), capture_completed_s=observed,
                    fit_started_s=fit_started, fit_finished_s=fit_finished,
                    uart_send_started_s=send_started, uart_write_completed_s=last_sent,
                    wire_age_ms=age_ms)

    last_ring_view=None
    last_ring_at=0.
    audit_error_reported=False
    def process(frame,mode,calibration=None,context_unused=None):
        nonlocal audit_error_reported
        nonlocal last_ring_view,last_ring_at
        nonlocal status,received,buffer,context,frame_count,sequence,last_sent,packets,current_run,epoch_revision,source_wire_context,last_callback,source_station_identity,station_gate
        now=time.monotonic();data=link.read_pending()
        if args.full_map and (last_callback is None or now-last_callback>.2):
            # Serial has no sender timestamp. Wait for the next status pair
            # after draining bytes accumulated while the camera was unavailable.
            buffer=b'';data=b''
        last_callback=now
        if data:
            buffer+=data
            if len(buffer)>65536:buffer=b''
            while b'\n' in buffer:
                line,buffer=buffer.split(b'\n',1)
                received_at=time.monotonic()
                if args.full_map and line.startswith((b'~Q9,',b'B91,')):
                    try: answer=servo9.receive(line)
                    except (ValueError,UnicodeError): continue
                    if answer and not args.preview_only and link.write(answer)!=len(answer):
                        raise OSError('A* response UART short write')
                    continue
                if args.full_map:
                    if line.startswith(b'BR1,'):
                        response=boot_ready_ack(line)
                        if response is not None:
                            boot_values=tuple(map(int,line.rstrip(b'\r').split(b',')[1:4]))
                            reset=boot_boundary.receive(*boot_values)
                            if reset:
                                station_gate=StationGate()
                                status=None;received=0.;context=None;current_run=None
                                source_wire_context=None;source_station_identity=None
                                sequence=0;frame_count=0;last_sent=0.;packets=0
                                frame_epoch.invalidate();frame_epoch.latest=None;frame_epoch.pending_reboot=False
                                epoch_revision=frame_epoch.revision
                                pickup_window.invalidate('mcu_boot_boundary')
                                missing_color.reset()
                                pickup_window.reset_first_observation();pickup_window.status=None
                                gate.reset();direct.reset();region_ui.reset();storage_ui.reset();storage.reset()
                                if rim is not None:rim.reset()
                            if link.write(response)!=len(response):raise OSError('Boot READY UART short write')
                            print('BOOT_READY_ACK '+response.decode('ascii').strip(),flush=True)
                            if reset:
                                servo9.reset();servo9.base=None;timings.clear()
                                buffer=b''
                                print('MCU_BOOT_BOUNDARY '+json.dumps(dict(zone=boot_values[0],epoch=boot_values[1],sequence=boot_values[2],resets=boot_boundary.resets)),flush=True)
                                show('等待主控新任务',neutral(frame) if not args.headless else frame)
                                return dict(region='transit',recognition_enabled=False,motor_commands_sent=False,mcu_boot_boundary=True),frame
                        continue
                    if line.startswith(b'VS1,'):
                        try:station=Station.parse(line)
                        except ValueError:
                            station_gate.paired=False
                            continue
                        if station.mode:mark(station,'announce',received_at)
                        station_link_expired=(station_gate.last_envelope_at is not None and
                                              received_at-station_gate.last_envelope_at>.5)
                        if station_gate.announce(station,received_at):
                            identity=(station.run,station.request,station.batch,station.mode)
                            if identity!=source_station_identity:
                                pickup_window.invalidate('station_identity_changed')
                                missing_color.reset()
                                pickup_window.reset_first_observation()
                                source_station_identity=identity
                            elif station_link_expired:
                                pickup_window.invalidate('station_link_expired')
                            status=None;context=None;frame_epoch.invalidate();frame_epoch.latest=None
                            frame_epoch.pending_reboot=False
                            gate.reset()
                            region_ui.reset();storage_ui.reset();storage.reset()
                            if station_link_expired or identity!=getattr(servo9,'last_station',None):current_run=None
                            servo9.last_station=identity
                        continue
                    if line.startswith(b'S31,'):
                        try:s31=parse_status(line+b'\n')
                        except (ValueError,UnicodeError):continue
                        if station_gate.accept_status(False,s31.run,s31.pose,s31.state,received_at):
                            boot_boundary.paired()
                            ui=region_ui if station_gate.station.mode in (1,2) else storage_ui
                            mark(station_gate.station,'paired',received_at)
                            ui.receive(line,received_at)
                        continue
                elif region_ui.receive(line,received_at):
                    status=None;context=None;frame_epoch.invalidate()
                    gate.reset();pickup_window.invalidate('stage3_status');current_run=None
                    continue
                if args.stage3_only:continue
                try:latest=decode_status(line)
                except (ValueError,UnicodeError):continue
                if args.full_map and not station_gate.accept_status(
                        True,latest['run'],latest['pose'],latest['state'],received_at):continue
                if args.full_map:
                    boot_boundary.paired()
                    mark(station_gate.station,'paired',received_at)
                if not frame_epoch.receive(latest,received_at,link_was_expired=status is not None and received_at-received>.60):continue
                if status!=latest:print('MCU_STATUS '+json.dumps(latest),flush=True)
                region_ui.source_received()
                pickup_window.receive(latest,received_at,link_was_expired=status is not None and received_at-received>.60)
                status=latest;received=received_at
        now=time.monotonic()
        metadata=camera_metadata(app.camera)
        acquired_after=station_gate.acquisition(metadata,now) if args.full_map else None
        station=station_gate.station if args.full_map else None
        if args.full_map and not station_gate.active(now):
            pickup_window.invalidate('station_status_expired')
            show('比赛视觉 | 待机',neutral(frame) if not args.headless else frame)
            return dict(region='transit',recognition_enabled=False,motor_commands_sent=False),frame
        if args.full_map and acquired_after is not None:
            mark(station,'frame',now)
        if not args.full_map:region_ui.capture_boundary(metadata)
        if (args.full_map and station.mode!=1) or (not args.full_map and region_ui.region=='stage3'):
            ui=storage_ui if args.full_map and station.mode in (3,4) else region_ui
            if args.full_map and ui.session.status and ui.session.status.state==1:
                # Warm the selected camera without publishing a positioning frame.
                warm_station(ui,station,frame,servo9)
                return dict(region='preparing',station_mode=station.mode,run=station.run,
                            pose=station.pose,recognition_enabled=False,motor_commands_sent=False),frame
            if args.full_map and acquired_after is None:
                ui.xy_filter=None
                ui.pipe.detector.reset()
                storage.reset_history()
                show('比赛视觉 | 等待工位新帧',frame)
                region={2:'storage_align',3:'storage_flat',4:'storage_stack'}.get(station.mode,station.mode)
                record=dict(region=region,recognition_enabled=False,motor_commands_sent=False)
                if station.mode==4 and ui.session.status is not None:
                    record['mcu_status']=dict(state=ui.session.status.state,
                                              run=ui.session.status.run,pose=ui.session.status.pose)
                if args.trial_reuse_rough_profile:
                    annotate_trial_record(record,station,None,
                                          getattr(ui.pipe,'alignment_reuse_unverified',False))
                return record,frame
            if args.full_map and station.mode in (2,3) and ui.session.status and ui.session.status.state==2:
                st=ui.session.status
                if st.run!=station.run or st.pose!=station.pose or acquired_after<=ui.session.fence:
                    return dict(region='transit',recognition_enabled=False,motor_commands_sent=False),frame
                storage.reset_history()
                record,image=control_frame(ui,station,metadata,frame,acquired_after,servo9,link,args.preview_only)
                samples.submit(station,image,record)
                if not args.preview_only:packets+=1
                if record['v9_status']:
                    mark(station,'valid',time.monotonic());first_valid(time.monotonic())
                if args.trial_reuse_rough_profile:
                    annotate_trial_record(record,station,None,record['alignment_reuse_unverified'])
                rendered=time.monotonic()
                identity=(station.run,station.pose,station.mode)
                if args.headless:
                    views=image
                elif last_ring_view is None or last_ring_view[0]!=identity or rendered-last_ring_at>=.1:
                    views=preview_frame(image,record)
                    show('V10.2',views)
                    last_ring_at=rendered
                    last_ring_view=(identity,views)
                else:views=last_ring_view[1]
                record['v901_render_ms']=(time.monotonic()-rendered)*1000
                return record,views
            if args.full_map and station.mode==4 and ui.session.status and ui.session.status.state==2:
                # Bypass the floor outer-ring runtime; use the corrected full-size image.
                image=ui.pipe.base.corrected(frame)
                ui.last_image=image;ui.last_result=None
                views=image
                record=dict(metric_candidate_valid=False,calibration_verified=False,
                            alignment_response_ready=ui.pipe.alignment_ready(),motor_commands_sent=False)
            else:
                record,views=ui.process(frame,metadata,preview_only=args.preview_only,
                                    acquired_after=acquired_after,full_map=args.full_map,
                                    storage=bool(args.full_map and station.ring and station.color),
                                    legacy_stack=bool(args.full_map and station.mode==4),
                                    headless=args.headless,station_mode=station.mode if args.full_map else 0)
            wire=record.pop('_wire',None)
            if args.full_map:
                wire=None
                st=ui.session.status
                if st and st.state==2 and st.run==station.run and st.pose==station.pose and acquired_after>ui.session.fence:
                    report=servo9.process(st.run,st.pose,station.mode,ui.last_image,ui.pipe,record,acquired_after)
                    record.update(observation_wire=report.decode('ascii').strip() if report is not None else None,
                                  pixel_in_window=bool(record.get('pixel_in_window')),
                                  v9_observation_valid=bool(record.get('v9_status')),
                                  motor_commands_sent=report is not None and not args.preview_only)
                    if not args.preview_only:wire=report
            if record.pop('_snapshot',False):cv2.imwrite(str(args.session_dir/'views-current.jpg'),views)
            if wire is not None:
                if link.write(wire)!=len(wire):raise OSError('Observation UART short write')
                packets+=1
            if args.full_map:
                if station.mode==4 and wire is not None:samples.submit(station,ui.last_image,record)
                if record.get('v9_status'):
                    mark(station,'valid',time.monotonic());first_valid(time.monotonic())
                if station.mode in (3,4):
                    record['region']='storage_flat' if station.mode==3 else 'storage_stack'
                elif station.mode==2:
                    record['region']='storage_align'
                response=storage.observe(station,ui.last_image,ui.last_result,
                                         ui.session.status.state,acquired_after,
                                         record['calibration_verified'] or
                                         record['alignment_response_ready'])
                if response is not None:
                    first_valid(time.monotonic())
                    record['ring_occupancy_wire']=response.decode('ascii').strip()
                    if not args.preview_only:
                        if link.write(response)!=len(response):raise OSError('Ring occupancy UART short write')
                        packets+=1
                if args.trial_reuse_rough_profile:
                    annotate_trial_record(record,station,response,
                                          getattr(ui.pipe,'alignment_reuse_unverified',False))
            title='第三段视觉 | 左：纠偏  右：物料放置'
            if args.full_map and station.mode in (3,4):
                title='暂存区视觉 | 平放' if station.mode==3 else '暂存区视觉 | 码垛'
            show(title,views)
            return record,views
        active=status is not None and now-received<=.60
        if not active:
            frame_epoch.invalidate();pickup_window.invalidate('status_inactive')
        new_frame=not args.full_map or acquired_after is not None
        ready_frame=active and new_frame and pickup_window.frame(metadata,now)
        if active and current_run!=status['run']:
            current_run=status['run']
            if rim is not None:rim.reset()
        key=(status['run'],status['state'],status['pose']) if active else None
        if key!=context:
            if rim is not None and not args.full_map:rim.reset()
            context=key;frame_count=0;gate.reset()
            wire_context=(status['run'],status['pose']) if active else None
            if not args.full_map or (wire_context is not None and wire_context!=source_wire_context):
                source_wire_context=wire_context;sequence=0
            if predictor is not None:predictor.pause()
        frame_count+=1
        source_alignment_tx = None
        source_pickup_tx = dict(sent=False,reason='not_in_pickup_state')
        source_alignment_diagnostic = None
        fit_started = time.monotonic()
        source_frame=processing.frame(frame)
        body=None;detected=None;raw_slots=None;effective_slots=None
        colors=[0,0,0];stopped=False;valid=False;prediction=None;inferred_pickup=None
        stamp=getattr(app.camera,'last_read_completed_time',None)
        observed=acquired_after if args.full_map else (stamp if isinstance(stamp,(int,float)) and stamp<=now else None)
        if args.full_map and active and status['state']==1:
            # Keep image processing hot; no pickup or XY motion from preparation frames.
            try:
                if rim is not None:rim.detector.detect(source_frame)
                else:estimate(frame,profile)
            except (ValueError,ArithmeticError) as exc:
                print('RIM_PREP',repr(exc),flush=True)
        if active and status['state']==2:
            rim_diagnostic=None
            rim_exception=None
            reason='WAIT_NEW_FRAME' if not new_frame else 'NOT_PROCESSED'
            if new_frame:
                reason='RIM_NOT_DETECTED'
                try:
                    body=estimate_native(rim,source_frame,frame,profile,estimate) if args.full_map else (rim.estimate(source_frame) if rim is not None else estimate(frame,profile))
                    rim_diagnostic=getattr(rim,'last_diagnostic',None)
                    body['observation_valid']=rim_observation_valid(body,SOURCE_RIM_MAX_RMS_PX)
                    valid=(args.full_map or frame_count>=2) and body['observation_valid']
                    if args.full_map:
                        valid=valid and list(frame.shape[1::-1])==src_ref['size']
                        body['pixel_error']=(np.asarray(native_center(body))-src_ref['target']).tolist()
                    if not body['observation_valid']:
                        reason='RMS_OVER_LIMIT'
                    elif not valid:
                        reason='WARMUP'
                    else:
                        reason='VALID'
                    if valid:
                        pickup_window.bind_rim(body['center_px'])
                        # Existing alignment is translational; compensate the observed rim shift.
                        pickup_window.rotation.center=pickup_window.rotation.base_center+np.asarray(body['center_px'])-pickup_window.rotation.reference_rim
                except (ValueError,ArithmeticError) as exc:
                    rim_diagnostic=getattr(rim,'last_diagnostic',None)
                    rim_exception=repr(exc)
                    if not args.full_map and rim_diagnostic and rim_diagnostic.get('detected') and not rim_diagnostic.get('stable'):
                        reason='FIVE_FRAME_UNSTABLE'
                    elif rim_diagnostic and rim_diagnostic.get('detected'):
                        reason='RIM_FIT_EXCEPTION'
                    else:
                        reason=('RIM_NOT_DETECTED' if rim_diagnostic is not None
                                else 'RIM_EXCEPTION')
            fit_finished=time.monotonic()
            combine_frame=(args.full_map and args.continuous_pick and ready_frame and
                           status['item']==0 and valid and within(native_center(body),src_ref))
            if args.full_map and new_frame and not combine_frame:
                source_alignment_tx=send_source_alignment(
                    status,body,valid,observed,fit_started,fit_finished,None)
        study=active and args.study_stopped_pose and status['state']==9
        if active and (ready_frame or study):
            if ready_frame and status['item']==0 and pickup_window.rotation_binding!=pickup_window.revision and not (args.full_map and status['state']==2 and body is None):
                try:
                    ready_body=body if body is not None else (estimate_native(rim,source_frame,frame,profile,estimate) if args.full_map else (rim.estimate(source_frame) if rim is not None else estimate(frame,profile)))
                    if rim_observation_valid(ready_body,SOURCE_RIM_MAX_RMS_PX):pickup_window.bind_rim(ready_body['center_px'])
                except (ValueError,ArithmeticError):pass
            detected=processing.detect(app.material_pickup_detector,frame,timestamp=observed)
            value=capture.json_value(detected);colors=value['slot_colors']
            raw_slots=effective_slots=list(colors)
            if not args.continuous_pick:
                stopped=gate.update(value,now,remaining=tuple(status['colors'][status['item']:]),
                    pose_id='mcu-observe',pose_sequence=status['pose'])
            if status['state']==6:valid=frame_count>=2
            if args.continuous_pick and ready_frame:
                target=status['colors'][status['item']]
                remaining=status['colors'][status['item']:]
                if args.full_map:
                    value,inferred_pickup=missing_color.observe(frame,value,status,observed)
                effective_slots=list(value['slot_colors'])
                prediction=pickup_window.observe(value,observed,target,remaining,
                    during_alignment=args.full_map and status['state']==2 and valid)
                stopped=prediction is not None
                if prediction is not None:colors=prediction['colors']
        else:
            gate.reset()
            if predictor is not None:predictor.pause()
        if active and status['state']==2:
            if combine_frame:
                source_alignment_tx = send_source_alignment(
                    status, body, valid, observed, fit_started, fit_finished, prediction)
            diagnostic_observed=(observed if observed is not None else
                (stamp if isinstance(stamp,(int,float)) and stamp<=time.monotonic() else None))
            age_ms=(source_alignment_tx.get('wire_age_ms') if source_alignment_tx else
                    (math.ceil((time.monotonic()-diagnostic_observed)*1000)
                     if diagnostic_observed is not None else None))
            source_alignment_diagnostic=dict(run=status['run'],pose=status['pose'],state=status['state'],
                sequence=source_alignment_tx.get('sequence') if source_alignment_tx else None,
                frame_age_ms=age_ms,
                raw_rms_px=(body.get('raw_fit_rms_px') if body is not None else
                            (rim_diagnostic or {}).get('raw_rms_px')),
                median_rms_px=(body.get('median_fit_rms_px') if body is not None else
                               (rim_diagnostic or {}).get('median_rms_px')),
                stable=(body.get('stable') if body is not None else
                        (rim_diagnostic or {}).get('stable')),
                candidate_valid=bool(valid),
                valid=(source_alignment_tx.get('valid') if source_alignment_tx else None),
                reason=reason,exception=rim_exception)
        send_phase=active and not args.preview_only and (
            (status['state']==2 and not args.full_map) or
            (status['state']==6 and not args.observe_motion))
        if active and status['state']==6:
            source_pickup_tx=dict(sent=False,reason='waiting_send_conditions',
                run=status['run'],pose=status['pose'],item=status['item'],
                candidate=prediction is not None,capture_completed_s=observed,
                first_gate=prediction['first_gate'] if prediction else None)
        if send_phase and (not args.full_map or station_gate.active(time.monotonic())) and observed is not None and time.monotonic()-last_sent>=.04:
            elapsed=(time.monotonic()-observed)*1000
            age=math.ceil(elapsed) if args.full_map else int(elapsed)
            if status['state']==6:
                source_pickup_tx.update(frame_age_ms=age,
                    reason='frame_age_exceeded' if args.full_map and age>160 else
                           'negative_frame_age' if age<0 else 'no_pickup_candidate')
            if 0<=age and (not args.full_map or age<=160):
                right,forward=body.get('right_forward_mm',(0,0)) if body is not None else (0,0)
                error=body.get('error_norm_mm',0) if body is not None else 0
                wire=None
                if status['state']==2:
                    sequence+=1;wire=observation(status['run'],status['pose'],sequence,valid,right,forward,error,False,colors,age)
                elif args.continuous_pick:
                    if prediction is not None:
                        sequence+=1
                        delays=prediction['start_delay_ms']
                        wire=gated_observation(status['run'],status['pose'],sequence,True,colors,age,
                            prediction['target_color'],delays,prediction['first_gate'],prediction['stable_ms'],
                            prediction['stop_age_ms'],prediction['observed_rotation_mdeg'])
                else:
                    sequence+=1;wire=observation(status['run'],status['pose'],sequence,valid,right,forward,error,stopped,colors,age)
                if (wire is None and status['state']==6 and args.continuous_pick
                        and ready_frame and pickup_window.forecast is not None
                        and pickup_window.current_speed is not None
                        and pickup_window.current_speed>direct.config['motion']['moving_speed_px_s']):
                    forecast=pickup_window.forecast
                    eta=forecast['eta_ms'];delays=[eta+1,eta+1,eta+1];delays[forecast['region_index']]=eta
                    sequence+=1
                    wire=gated_observation(status['run'],status['pose'],sequence,False,colors,age,
                        forecast['next_color'],delays,0,0,0,0)
                if wire is None and status['state']==6 and ready_frame:
                    # Fresh image, no pickup permission and no actuator forecast.
                    sequence+=1
                    wire=observation(status['run'],status['pose'],sequence,False,
                                     0,0,0,False,(0,0,0),age)
                if wire is not None:
                    pickup_send_started=time.monotonic()
                    if link.write(wire)!=len(wire):raise OSError('Observation UART short write')
                    last_sent=time.monotonic();packets+=1
                    if status['state']==6:
                        wire_fields=wire.decode('ascii').strip().split(',')
                        source_pickup_tx.update(sent=True,sequence=int(wire_fields[3]),
                            valid=bool(int(wire_fields[4])),target_ready=bool(int(wire_fields[8])),
                            frame_age_ms=int(wire_fields[12]),wire=wire.decode('ascii').strip(),
                            uart_send_started_s=pickup_send_started,uart_write_completed_s=last_sent)
                        if int(wire_fields[4]):source_pickup_tx['reason']='valid_pickup_sent'
                    if args.full_map and (valid if status['state']==2 else prediction is not None or stopped):
                        first_valid(last_sent)
        # Send fresh observations before frame copies, overlays and GUI rendering.
        alignment=frame if args.headless else frame.copy()
        pickup=frame if args.headless else frame.copy()
        if body is not None:
            try:
                center=tuple(round(x-1) for x in body['center_px'])
                if not args.headless and body['observation_valid']:cv2.circle(alignment,center,round(body['radius_px']),(0,255,0),2)
                ref=tuple(map(round,src_ref['target'])) if args.full_map else tuple(round(x-1) for x in profile['reference_center_px'])
                if not args.headless:cv2.drawMarker(alignment,ref,(0,255,255),cv2.MARKER_CROSS,30,3)
                text=('Native error %.1f, %.1f px'%tuple(body['pixel_error'])) if args.full_map else str(body['error_norm_mm'])
                if not args.headless:cv2.putText(alignment,text,(20,95),cv2.FONT_HERSHEY_SIMPLEX,1,(0,255,255),2)
            except (ValueError,ArithmeticError):pass
        if not args.headless and detected is not None:
            draw_pickup_geometry(pickup,value,app.material_pickup_detector.config)
        title=STATES.get(status['state'],'Ready') if active else 'Waiting for robot'
        for image in (() if args.headless else (alignment,pickup)):
            cv2.putText(image,title,(20,45),cv2.FONT_HERSHEY_SIMPLEX,1,(0,255,255),2)
            if active:cv2.putText(image,f"Progress {status['item']}/3",(20,145),cv2.FONT_HERSHEY_SIMPLEX,1,(0,255,255),2)
        if not args.headless and active and status['state']==7:
            cv2.putText(pickup,'Recognition paused during motion',(20,95),cv2.FONT_HERSHEY_SIMPLEX,1,(0,255,255),2)
        rotation_info=pickup_window.rotation_diagnostic()
        learning=False
        views=pickup if args.headless else compose(alignment,pickup,status,active=active,body=None if args.full_map else body,observe_motion=args.observe_motion,learning=learning,preview_only=args.preview_only,initial_rotation=rotation_info,pickup_window=pickup_window.diagnostic(),trigger_info=direct.diagnostic(),candidate=prediction)
        show('原料区视觉 | 左：纠偏  右：抓取',views)
        if frame_count==2 and not args.headless:
            cv2.imwrite(str(args.session_dir/'views-current.jpg'),views)
        pickup_audit=None
        if active and status['state']==6 and status['item']<len(status['colors']):
            target=status['colors'][status['item']]
            window=pickup_window.diagnostic()
            reason=source_pickup_tx['reason']
            if detected is None:
                reason=window['reason'] if not window['accepted'] else 'no_detection'
            elif target not in effective_slots and prediction is None:
                reason='target_absent_from_slots'
            elif args.continuous_pick and prediction is None:
                reason=rotation_info['release_reason']
            pickup_audit=dict(run=status['run'],pose=status['pose'],item=status['item'],
                capture_s=observed,target=target,raw_slots=raw_slots,effective_slots=effective_slots,
                stable_frames=window['stable_frames'],required_frames=window['required_frames'],
                window_reason=window['reason'],decision=reason,tx_reason=source_pickup_tx['reason'],
                tx_sequence=source_pickup_tx.get('sequence'),grasp_verified=None)
            # Persist after UART submission, even when the main recorder samples frames.
            try:
                with (args.session_dir/'pickup-audit.jsonl').open('a',encoding='utf8') as audit_file:
                    audit_file.write(json.dumps(capture.json_value(pickup_audit),ensure_ascii=False)+'\n')
            except (OSError,ValueError,TypeError) as exc:
                if not audit_error_reported:
                    print('pickup-audit write failed',exc,file=sys.stderr,flush=True)
                    audit_error_reported=True
        return dict(mode='M',mcu_status=status,body=body,detection=capture.json_value(detected),
            pickup_audit=pickup_audit,
            stop_confirmation=direct.diagnostic(),direct_frame_trigger=prediction,prediction_used=False,continuous_pick=args.continuous_pick,
            initial_rotation=rotation_info,pickup_window=pickup_window.diagnostic(),
            inferred_pickup=inferred_pickup,
            frame_epoch=frame_epoch.diagnostic(),prearrival_motion='UNKNOWN',premotion_exception_enabled=False,
            source_processing_size=[1280,960],source_capture_size=[1920,1080],
            next_pick_precalculated_regions=['left','right','down'],predicted_action_allowed=False,
            observation_host_timestamp=observed,exposure_timestamp_verified=False,
            source_alignment_tx=source_alignment_tx,
            source_pickup_tx=source_pickup_tx,
            source_alignment_diagnostic=source_alignment_diagnostic,
            observe_motion_only=args.observe_motion,recognition_enabled=detected is not None,
            stationary=stopped,measurement_packets_sent=packets,motor_commands_sent=False),pickup

    def process_connected(frame,mode,calibration=None,context_unused=None):
        nonlocal buffer,status,received,context,current_run,last_callback,station_gate
        nonlocal last_ring_view,frame_count,epoch_revision
        if link.connect():
            try:
                return process(frame,mode,calibration,context_unused)
            except LinkLost:
                # No retransmit. Keep sequence numbers for a same-pose reconnect.
                buffer=b'';status=None;received=0.;context=None;current_run=None
                last_callback=None;last_ring_view=None;frame_count=0
                frame_epoch.invalidate();frame_epoch.latest=None;frame_epoch.pending_reboot=False
                epoch_revision=frame_epoch.revision
                pickup_window.invalidate('uart_disconnected');pickup_window.status=None
                missing_color.reset();gate.reset();direct.reset();region_ui.reset()
                if rim is not None:rim.reset()
                if predictor is not None:predictor.pause()
                if args.full_map:
                    station_gate=StationGate()
                    storage_ui.reset();storage.reset();servo9.reset();servo9.base=None
        show('串口断开，等待重连',neutral(frame) if not args.headless else frame)
        return dict(region='transit',uart_connected=False,recognition_enabled=False,
                    motor_commands_sent=False),frame

    capture.process=process_connected
    print('CONFIG '+json.dumps({'body_profile_sha256':hashlib.sha256(args.body_profile.read_bytes()).hexdigest(),
        'material_config_sha256':hashlib.sha256(args.material_pickup_config.read_bytes()).hexdigest(),
        'hsv_config_path':str(args.material_color_config.resolve()),
        'hsv_config_sha256':hashlib.sha256(args.material_color_config.read_bytes()).hexdigest(),
        'full_map':args.full_map,
        'headless':args.headless,'display_mode':'off' if args.headless else 'window',
        'source_first_rotation_required_deg':0,
        'pickup_required_frames':direct.required_frames,'pickup_ui_policy':'actual_window_trigger_v1_fixed_shell',
        'motor_commands_sent':False,'mcu_status_rx_enabled':True,
        'observation_tx_enabled':not args.preview_only,'app_serial_link':'DISABLED_separate_from_status_rx'}),flush=True)
    sys.argv=[str(CODE/'source_observe.py'),'--mode','M','--duration','0','--session-dir',str(args.session_dir),
        '--material-pickup-config',str(args.material_pickup_config),
        '--material-color-config',str(args.material_color_config)]
    if args.camera_size:
        sys.argv.extend(('--width',str(args.camera_size[0]),'--height',str(args.camera_size[1])))
    if args.headless:sys.argv.extend(('--display','off'))
    try:return capture.main()
    finally:
        link.close()
        if not args.headless:cv2.destroyWindow(window)

if __name__=='__main__':raise SystemExit(main())
