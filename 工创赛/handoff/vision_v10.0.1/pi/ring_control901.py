"""V9.0.1 control path for existing LatestProjectCamera and RingRowPipeline."""
import time
from dataclasses import asdict

def control_frame(ui, station, metadata, frame, acquired, servo, link, preview):
    from station_metric_window import observe, reacquire_stack
    start=time.monotonic()
    st=ui.session.status
    ui.frame_id+=1
    ui.acquired_after=acquired
    ui.warm(tuple(frame.shape[1::-1]))
    pipe=ui.pipe
    pipe.select_ground_outer_rings(False)
    calibrated=pipe.verified()
    ready=pipe.alignment_ready()
    image,raw=pipe.detect(frame)
    raw=reacquire_stack(pipe,frame,raw,(st.run,st.pose))
    detected_at=time.monotonic()
    ui.last_result=raw
    ui.last_image=image
    stable=bool(raw and raw.stable)
    eligible=(0<=detected_at-ui.session.last_status_at<=.5 and
              acquired>ui.session.fence and (calibrated or ready))
    result,quality=observe(ui,st,metadata,eligible,raw,detected_at)
    seen=bool(result and result.detected)
    record=dict(region='storage_align' if station.mode==2 else 'storage_flat',
                mcu_status=asdict(st),station_metric_window=quality,
                station_frame_age_budget_ms=160,capture_start_lower_bound=acquired,
                exposure_timestamp_verified=False,calibration_verified=calibrated,
                alignment_response_ready=ready,alignment_reuse_unverified=bool(
                    getattr(pipe,'alignment_reuse_unverified',False)),
                original_static_stable=stable,detected=seen,
                metric_candidate_valid=bool(quality['ready'] and seen and result.stable),
                actual_ring_centers_px=list(result.centers_px) if seen else None,
                actual_row_yaw_deg=float(result.station_yaw_deg) if seen else None,
                alignment_target_center_px=list(map(float,pipe.target)),
                detector_detail=getattr(raw,'detail',None),
                detector_scope=getattr(raw,'detection_scope',None),
                preview_only=preview,motor_commands_sent=False)
    report=servo.process(st.run,st.pose,station.mode,image,pipe,record,acquired)
    before_write=time.monotonic()
    if not preview:
        if link.write(report)!=len(report):raise OSError('O92 short write')
        record['motor_commands_sent']=True
    sent=time.monotonic()
    record.update(observation_wire=report.decode('ascii').strip(),
                  v901_camera_seq=metadata['sequence'],
                  v901_pre_ms=(start-acquired)*1000,
                  v901_detect_ms=(detected_at-start)*1000,
                  v901_control_ms=(before_write-detected_at)*1000,
                  v901_write_ms=(sent-before_write)*1000)
    return record,image

def preview_frame(image,record):
    import cv2
    # Resize only the monitor view, after the control packet is on the wire.
    import numpy as np
    view=np.zeros((400,960,3),dtype=np.uint8)
    scale=min(960/image.shape[1],286/image.shape[0])
    width,height=round(image.shape[1]*scale),round(image.shape[0]*scale)
    left=(960-width)//2
    view[80:80+height,left:left+width]=cv2.resize(image,(width,height),interpolation=cv2.INTER_LINEAR)
    def pt(p):return left+round(p[0]*scale),80+round(p[1]*scale)
    row=record['actual_ring_centers_px']
    if row:
        cv2.line(view,pt(row[0]),pt(row[2]),(0,220,80),2)
        for p in row:cv2.drawMarker(view,pt(p),(0,255,0),cv2.MARKER_CROSS,14,2)
    cv2.drawMarker(view,pt(record['alignment_target_center_px']),(0,0,255),cv2.MARKER_CROSS,20,2)
    text='%s   dx %+.1f   dy %+.1f px   yaw %+.2f deg   %d ms'%(
        record['v9_reason'],*record['v9_error'],record['v9_age'])
    cv2.putText(view,text,(18,391),cv2.FONT_HERSHEY_SIMPLEX,.74,(20,230,255),2)
    return view
