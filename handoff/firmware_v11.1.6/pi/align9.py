"""V10.2 visual servo. All image coordinates are in the corrected full-resolution image."""
import math,time
import cv2
import numpy as np
from route9 import packet,unpack,reply

from ring102 import detect, rows
from pixel101 import observation_fields, refs_for, within, timed_packet, xy_tolerance_px

def yaw(points):
    a=np.array(points,float)
    v=np.linalg.svd(a-a.mean(0),full_matrices=False)[2][0]
    return (math.degrees(math.atan2(v[1],v[0]))+90)%180-90


def material(image,colors,ids,calib,prior=None):
    # The existing prior admits centres within 0.5 diameter. Keep the full
    # contour and a margin for the 1.45 diameter largest accepted ellipse.
    offset=np.zeros(2)
    if prior is not None:
        radius=math.ceil(1.5*calib['diameter_px'])
        x,y=np.rint(prior).astype(int)
        left,top=max(0,x-radius),max(0,y-radius)
        image=image[top:y+radius,left:x+radius]
        offset=np.array([left,top])
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    lab=cv2.cvtColor(image,cv2.COLOR_BGR2LAB)
    width=float(calib['diameter_px'])
    # B91 maps the first layer to physical slots. Detect only the middle colour.
    for color in (ids[1],):
        mask=np.zeros(hsv.shape[:2],np.uint8)
        for r in colors[color]:
            mask|=cv2.inRange(hsv,tuple(r['lower']),tuple(r['upper']))
        # Derive a/b seeds from the actual HSV candidates under current lighting.
        samples=lab[mask!=0]
        if len(samples)<5:return None
        lo,hi=np.percentile(samples[:,1:],[5,95],axis=0)
        chroma=cv2.inRange(lab,(0,*map(float,lo)),(255,*map(float,hi)))
        mask|=chroma&cv2.dilate(mask,np.ones((5,5),np.uint8))
        choices=[]
        for c in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[-2]:
            if len(c)<5:continue
            p,(a,b),_=cv2.fitEllipse(c)
            if not .45*width<=max(a,b)<=1.45*width:continue
            x,y,w,h=cv2.boundingRect(c)
            full=(min(a,b)>.6*max(a,b) and cv2.contourArea(c)>.65*math.pi*a*b/4
                  and x>0 and y>0 and x+w<mask.shape[1] and y+h<mask.shape[0])
            choices.append((np.asarray(p)+offset,full))
        if prior is not None and color==ids[1]:
            choices=[v for v in choices if np.linalg.norm(prior-v[0])<=width*.5]
        return (choices[0][0],None,choices[0][1]) if len(choices)==1 else None

class Servo:
    def __init__(self,colors,refs):
        self.colors={int(x['color_id']):x['ranges'] for x in colors['colors']}
        self.refs=refs
        self.base=None
        self.seq=time.monotonic_ns()//1000000 & 0x7fffffff
        self.reset()
    def reset(self):
        self.fine_count=0;self.key=None;self.anchor=None;self.spacing=0;self.last=0;self.fine=None;self.diameter=None;self.misses=0
    def receive(self,line):
        if line.startswith(b'~Q9,'):return reply(line)
        if line.startswith(b'B91,'):
            _,run,colors,pos=unpack(line)
            self.base=None
            if sorted(pos)!=list('123') or len(colors)!=3 or len(set(colors))!=3 or not set(colors)<=set('123456'):
                raise ValueError('invalid base layout')
            self.base=int(run),[int(colors[pos.index(i)]) for i in '123']
    def rings(self,image,record):
        ref=self.refs[str(self.key[2])]
        h,w=image.shape[:2]
        origin=self.anchor if self.anchor is not None else np.asarray(ref['target'])
        spacing=self.spacing or ref['spacing_px']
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
            if len(candidates)==1:
                v,d,full,rms,quality=candidates[0]
                record['observed_diameter_px']=d
            if (len(candidates)==1 and full and quality and self.diameter is not None
                    and .9*self.diameter<=d<=1.1*self.diameter):
                self.fine=v;self.misses=0
                self.fine_count+=1
                # Refresh the measured row with the existing OX2 stage 1 message.
                # A missed refresh must not fabricate a zero-angle measurement.
                if self.fine_count%3==0:
                    record['row_refresh']='unavailable'
                    points=detect(image,640)
                    triples=list(rows(points,w))
                    if len(triples)==1 and np.linalg.norm(triples[0][1]-v)<.4*spacing:
                        line=triples[0]
                        fits=[q for q in points if q[2] and any(np.array_equal(q[0],p) for p in line)]
                        if len(fits)==3:
                            mid=next(q for q in fits if np.array_equal(q[0],line[1]))
                            self.fine=None
                            record.update(row_refresh='measured',actual_ring_centers_px=line.tolist(),
                                          detect_size=[640,360],ring_roi=None,ring_phase=1,
                                          observed_diameter_px=mid[1],ring_fit_quality_pass=True,
                                          ring_fit_rms_detect_px=max(q[3] for q in fits))
                            return line[1],line,True
                record['ring_phase']=2
                record['ring_fit_quality_pass']=True
                record['ring_fit_rms_detect_px']=rms
                return v,None,False
            if candidates:record['ring_fit_quality_rejected']=True
            self.misses+=1
            if self.misses<2:return None
            self.fine=None;self.diameter=None;self.misses=0
        record.update(detect_size=[640,360],ring_roi=None,ring_phase=0)
        points=detect(image,640)
        triples=list(rows(points,w))
        if len(triples)==1:
            line=triples[0]
            if self.anchor is not None and np.linalg.norm(line[1]-origin)>.4*spacing:return None
            quality=[q[3] for q in points if q[2] and any(np.linalg.norm(q[0]-p)<1e-6 for p in line)]
            record['ring_fit_quality_pass']=len(quality)==3
            record['ring_fit_rms_detect_px']=max(quality) if quality else None
            if len(quality)!=3:return None
            middle=next(q for q in points if q[2] and np.array_equal(q[0],line[1]))
            record.update(actual_ring_centers_px=line.tolist(),ring_phase=1,
                          observed_diameter_px=middle[1])
            return line[1],line,True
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
        if self.key!=key or acquired-self.last>budget:self.reset();self.key=key
        fresh=acquired>self.last
        self.last=acquired
        self.seq=(self.seq+1)&0xffffffff or 1
        if mode==4 and self.refs['4'] is None:
            self.reason='stack_reference_pending'
            record.update(v9_reason=self.reason,v9_status=0,pixel_in_window=False,
                          v9_center=None,alignment_target_center_px=None)
            return None
        ref=refs_for(self.refs,mode)
        center=line=found=None
        reason='missing'
        if not fresh:reason='duplicate'
        elif list(image.shape[1::-1])!=ref['size']:reason='size'
        elif mode==4:
            if not self.base or self.base[0]!=run:reason='need_base'
            else:
                record['middle_color']=self.base[1][1]
                found=material(image,self.colors,self.base[1],ref,self.anchor)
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
        elif mode==4:
            self.anchor=np.asarray(center) if valid else None
        self.reason='pixel' if valid else reason
        phase=record.get('ring_phase',0) if mode in (2,3) else 0
        tolerance=xy_tolerance_px(mode,phase)
        if record.get('ring_fit_quality_rejected') and not valid:reason='ring_fit_quality'
        detector_scale=1.0
        if mode in (2,3) and record.get('detect_size'):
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
                      v9_hwt=(mode==4),v9_command=None)
        fields=observation_fields(run,pose,self.seq,mode,ref,center,max(age,0))
        ring=mode in (2,3)
        if ring:fields+= (record.get('ring_phase',0),round((angle or 0)*1000) if valid else 0)
        wire=timed_packet('OX2' if ring else 'OX1',fields)
        wire_age=int(wire.split(b',')[12])
        record['wire_age_ms']=wire_age
        if wire_age>500:
            record.update(v9_status=0,pixel_in_window=False,v9_reason='age')
        elif ring and valid and line is not None and abs(angle)<=1 and record['pixel_in_window']:
            self.diameter=record['observed_diameter_px']
            self.fine=np.asarray(center).copy()
        return wire
