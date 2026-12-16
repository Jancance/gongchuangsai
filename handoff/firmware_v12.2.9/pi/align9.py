"""V10.2 visual servo. All image coordinates are in the corrected full-resolution image."""
import math,time
import cv2
import numpy as np
from route9 import packet,unpack,reply

from ring102 import detect,rows
from pixel101 import observation_fields, refs_for, within, timed_packet, xy_tolerance_px

def yaw(points):
    a=np.array(points,float)
    v=np.linalg.svd(a-a.mean(0),full_matrices=False)[2][0]
    return (math.degrees(math.atan2(v[1],v[0]))+90)%180-90


from ring_fit import band,search,row
from stack_top import material

class Servo:
    def __init__(self,colors,refs):
        self.colors={int(x['color_id']):x['ranges'] for x in colors['colors']}
        self.refs=refs
        self.base=None
        self.seq=time.monotonic_ns()//1000000 & 0x7fffffff
        self.reset()
    def reset(self):
        self.fine_count=0;self.key=None;self.anchor=None;self.spacing=0;self.last=0;self.fine=None;self.diameter=None;self.misses=0
        self.hint=None;self.hint_time=0;self.top=None
    def receive(self,line):
        if line.startswith(b'~Q9,'):return reply(line)
        if line.startswith(b'B91,'):
            _,run,colors,pos=unpack(line)
            self.base=None
            if sorted(pos)!=list('123') or len(colors)!=3 or len(set(colors))!=3 or not set(colors)<=set('123456'):
                raise ValueError('invalid base layout')
            self.base=int(run),[int(colors[pos.index(i)]) for i in '123']
    def ground(self,image,record,stack=False):
        ref=self.refs['3' if stack else str(self.key[2])]
        spacing=ref['spacing_px']
        points=search(image,spacing,record)
        found=row(points,spacing,stack)
        if found is None:return
        line,d,inferred=found
        if not inferred:
            # Retain the geometric row checks on independently fitted strokes.
            fits=[(q[0],q[1],True) for q in points if any(np.array_equal(q[0],p) for p in line)]
            if len(list(rows(fits,image.shape[1])))!=1:return
        if self.anchor is not None and np.linalg.norm(line[1]-self.anchor)>.4*spacing:
            record['row_reject']='anchor_distance'
            return
        record.update(ring_phase=1,observed_diameter_px=d,ring_fit_quality_pass=True,
                      actual_ring_centers_px=None if inferred else line.tolist(),
                      fitted_row=line.tolist(),middle_inferred=inferred,
                      detect_size=[640,360],ring_roi=None)
        return line[1],line,True

    def rings(self,image,record):
        ref=self.refs[str(self.key[2])]
        h,w=image.shape[:2]
        origin=self.anchor if self.anchor is not None else np.asarray(ref['target'])
        spacing=self.spacing or ref['spacing_px']
        if self.anchor is None and self.hint is not None and 0<=self.last-self.hint_time<=.5:
            origin=self.hint
            record['search_hint']=origin.tolist()
        record.update(capture_size=[w,h],actual_ring_centers_px=None,ring_phase=0,
                      ring_fit_quality_pass=False,ring_fit_rms_detect_px=None,
                      ring_fit_rms_limit_detect_px=2.0)
        if self.fine is not None and min(w,h)>=480:
            x,y=(int(a) for a in np.clip(np.rint(self.fine)-240,0,[w-480,h-480]))
            roi=(x,y,x+480,y+480)
            record.update(detect_size=[160,160],ring_roi=roi,ring_phase=2)
            candidates=[q for q in detect(image,160,roi)
                        if np.linalg.norm(q[0]-origin)<spacing*.35]
            record['reference_diameter_px']=self.diameter
            record['local_candidates']=[[*v,d,bool(full),rms,bool(ok)] for v,d,full,rms,ok in candidates]
            if len(candidates)==1:
                v,d,full,rms,quality=candidates[0]
                record['raw_band_diameter_px']=d
                fit=band(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),v,ref['spacing_px'],.28)
                if fit is None or fit[3]<10:quality=False
                else:
                    v,d=fit[:2]
                    record['observed_diameter_px']=d
                    record['band_rms_native_px']=fit[2]
            if (len(candidates)==1 and full and quality and self.diameter is not None
                    and .9*self.diameter<=d<=1.1*self.diameter):
                self.fine=v;self.misses=0
                self.fine_count+=1
                # Refresh the measured row with the existing OX2 stage 1 message.
                # A missed refresh must not fabricate a zero-angle measurement.
                if self.fine_count%3==0:
                    record['row_refresh']='unavailable'
                    measured=self.ground(image,record)
                    if measured is not None:
                        self.fine=None
                        record['row_refresh']='measured'
                        return measured
                record['ring_phase']=2
                record['ring_fit_quality_pass']=True
                record['ring_fit_rms_detect_px']=rms
                return v,None,False
            if candidates:record['ring_fit_quality_rejected']=True
            self.misses+=1
            if self.misses<2:return None
            self.fine=None;self.diameter=None;self.misses=0
        record.update(detect_size=[640,360],ring_roi=None,ring_phase=0)
        measured=self.ground(image,record)
        if measured is not None:return measured
        points=detect(image,640)
        record['ordinary_centers']=[q[0].tolist() for q in points]
        candidates=[(v,rms,quality) for v,d,_,rms,quality in points
                    if np.linalg.norm(v-origin)<spacing*.35]
        near=[(v,rms) for v,rms,quality in candidates if quality]
        if len(near)==1:
            record['ring_fit_quality_pass']=True
            record['ring_fit_rms_detect_px']=near[0][1]
            return near[0][0],None,False
        if candidates:record['ring_fit_quality_rejected']=True
        return None
    def process(self,run,pose,mode,image,pipe,record,acquired,now=time.monotonic):
        key=(run,pose,mode)
        budget=.5
        if self.key!=key or acquired-self.last>budget:
            hint=None
            if (self.key and self.key[0]==run and self.key[2]==mode and mode in (2,3)
                    and pose==self.key[1]+1 and 0<acquired-self.hint_time<=budget):
                hint=self.hint
            stamp=self.hint_time
            self.reset();self.key=key
            self.hint=hint;self.hint_time=stamp
        fresh=acquired>self.last
        self.last=acquired
        self.seq=(self.seq+1)&0xffffffff or 1
        if mode==4 and self.refs['4'] is None:
            self.reason='stack_reference_pending'
            record.update(v9_reason=self.reason,v9_status=0,pixel_in_window=False,
                          v9_center=None,alignment_target_center_px=None)
            return None
        coarse=mode==4 and self.fine is None
        ref=refs_for(self.refs,3 if coarse else mode)
        if mode==4:
            record.update(ring_phase=1 if coarse else 2,stack_stage='ground' if coarse else 'top')
        center=line=found=None
        reason='missing'
        if not fresh:reason='duplicate'
        elif list(image.shape[1::-1])!=ref['size']:reason='size'
        elif mode==4:
            if coarse:
                found=self.ground(image,record,True)
            elif not self.base or self.base[0]!=run:reason='need_base'
            else:
                record['middle_color']=self.base[1][1]
                found=material(image,self.colors,self.base[1],ref,self.top,record)
        else:
            found=self.rings(image,record)
        if found is not None:
            center,line,full=found
            if mode==4 and not full:reason='partial';center=None
        target=np.asarray(ref['target'])
        err=np.asarray(center)-target if center is not None else np.zeros(2)
        angle=yaw(line) if line is not None else None
        age=math.ceil((now()-acquired)*1000)
        if not 0<=age<=budget*1000:reason='age';center=None
        valid=center is not None
        if valid and line is not None:
            self.anchor=np.asarray(center).copy()
            self.spacing=np.linalg.norm(line[2]-line[0])/2
        elif mode==4 and not coarse:
            self.top=np.asarray(center) if valid else None
        self.reason='pixel' if valid else reason
        phase=record.get('ring_phase',0)
        tolerance=xy_tolerance_px(3 if coarse else mode,phase)
        if record.get('ring_fit_quality_rejected') and not valid:reason='ring_fit_quality'
        detector_scale=1.0
        if record.get('detect_size'):
            roi=record.get('ring_roi')
            native_width=(roi[2]-roi[0]) if roi else image.shape[1]
            detector_scale=native_width/record['detect_size'][0]
        record.update(xy_tolerance_native_px=tolerance,
                      xy_tolerance_detect_px=tolerance/detector_scale)
        self.reason='pixel' if valid else reason
        record.update(pixel_in_window=valid and within(center,ref,tolerance),v9_reason=self.reason,v9_status=2 if valid else 0,v9_age=age,
                      v9_error=[float(err[0]),float(err[1]),angle or 0.],
                      v9_center=None if not valid else list(map(float,center)),
                      row_angle_deg=angle,alignment_target_center_px=ref['target'],
                      v9_hwt=False,v9_command=None)
        fields=observation_fields(run,pose,self.seq,mode,ref,center,max(age,0))
        ring=mode in (2,3,4)
        if ring:fields+= (record.get('ring_phase',0),round((angle or 0)*1000) if valid else 0)
        wire=timed_packet('OX2' if ring else 'OX1',fields)
        wire_age=int(wire.split(b',')[12])
        record['wire_age_ms']=wire_age
        if wire_age>500:
            record.update(v9_status=0,pixel_in_window=False,v9_reason='age')
        elif ring and valid and line is not None and abs(angle)<=1 and record['pixel_in_window']:
            self.diameter=record['observed_diameter_px']
            self.fine=np.asarray(center).copy()
        if wire_age<=500 and valid and mode in (2,3):
            self.hint=np.asarray(center).copy();self.hint_time=acquired
        return wire
