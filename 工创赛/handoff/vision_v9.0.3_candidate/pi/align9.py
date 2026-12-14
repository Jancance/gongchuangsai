"""V9 visual servo. All image coordinates are in the corrected full-resolution image."""
import math,time,json
from itertools import combinations
from pathlib import Path
import cv2
import numpy as np
from route9 import packet,unpack,reply

XY_TOLERANCE_MM=5.0
YAW_ENTER_DEG=1.5
YAW_EXIT_DEG=1.0
YAW_DEADBAND_RETRY_FRAMES=3
FINAL_LOCK_FRAMES=3
FIRMWARE_LOCK_MAX_PX=2.0

def yaw(points):
    a=np.array(points,float)
    v=np.linalg.svd(a-a.mean(0),full_matrices=False)[2][0]
    return (math.degrees(math.atan2(v[1],v[0]))+90)%180-90

def row_ok(p):
    a,b,c=np.asarray(p,float)
    u,v=b-a,c-b
    d=np.linalg.norm(c-a)
    return d>0 and .85*np.linalg.norm(v)<=np.linalg.norm(u)<=1.15*np.linalg.norm(v) and abs(u[0]*v[1]-u[1]*v[0])<=.07*d*d and np.dot(u,v)>0

def concentric(image):
    # Cluster at native resolution. Do not invent missing centres.
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    edges=cv2.Canny(cv2.GaussianBlur(gray,(5,5),1),50,140)
    contours=cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)[-2]
    groups=[]
    for c in sorted(contours,key=len,reverse=True)[:96]:
        if len(c)<10:continue
        center,(a,b),_=cv2.fitEllipse(c)
        if not (8<min(a,b) and max(a,b)<min(gray.shape) and min(a,b)>.35*max(a,b)):continue
        p=np.array(center)
        for g in groups:
            if np.linalg.norm(g[0][0]-p)<max(3,.025*max(a,b)):break
        else:
            g=[];groups.append(g)
        g.append((p,max(a,b)))
    out=[]
    for g in groups:
        bands=[]
        for d in sorted(x[1] for x in g):
            if not bands or d-bands[-1]>max(3,.035*d):bands.append(d)
        if len(g)>=5 and len(bands)>=4:
            out.append((np.median([x[0] for x in g],axis=0),bands[-1]))
    return out[:12]

def material(image,colors,ids,calib,prior=None):
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    lab=cv2.cvtColor(image,cv2.COLOR_BGR2LAB)
    width=float(calib['diameter_px'])
    result=[]
    for color in ids:
        mask=np.zeros(hsv.shape[:2],np.uint8)
        for r in colors[color]:
            mask|=cv2.inRange(hsv,tuple(r['lower']),tuple(r['upper']))
        # Derive a/b seeds from the actual HSV candidates under current lighting.
        samples=lab[mask!=0]
        if len(samples)<5:result.append(None);continue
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
            choices.append((np.asarray(p),full))
        if prior is not None and color==ids[1]:
            choices=[v for v in choices if np.linalg.norm(prior-v[0])<=width*.5]
        result.append(choices[0] if len(choices)==1 else None)
    mid=result[1]
    if mid is None:return None
    line=[v[0] for v in result] if all(v and v[1] for v in result) else None
    return mid[0],line if line is not None and row_ok(line) else None,mid[1]

class Servo:
    def __init__(self,colors,profile=None):
        self.colors={int(x['color_id']):x['ranges'] for x in colors['colors']}
        self.top=profile
        self.base=None
        self.seq=time.monotonic_ns()//1000000 & 0x7fffffff
        self.reset()
    def reset(self):
        self.key=None;self.anchor=None;self.spacing=0;self.count=0;self.last=0
        self.yaw_active=None;self.yaw_deadband_count=0
    def receive(self,line):
        if line.startswith(b'~Q9,'):return reply(line)
        if line.startswith(b'B91,'):
            _,run,colors,pos=unpack(line)
            self.base=None
            if sorted(pos)!=list('123') or len(colors)!=3 or len(set(colors))!=3 or not set(colors)<=set('123456'):
                raise ValueError('invalid base layout')
            self.base=int(run),[int(colors[pos.index(i)]) for i in '123']
    def rings(self,image,record):
        centers=record.get('actual_ring_centers_px')
        full=bool(record.get('metric_candidate_valid') and record.get('original_static_stable'))
        if centers is None or len(centers)!=3 or not row_ok(centers):
            groups=concentric(image)
            rows=[]
            for tri in combinations(groups,3):
                tri=sorted(tri,key=lambda g:g[0][0])
                row=[g[0] for g in tri]
                if not row_ok(row):continue
                span=np.linalg.norm(row[2]-row[0])
                if span>=image.shape[1]*.14 and all(.19*span<g[1]<.45*span for g in tri):rows.append(row)
            if len(rows)==1:
                centers=rows[0]
                full=True
            elif self.anchor is not None:
                candidates=[p for p,d in groups if np.linalg.norm(p-self.anchor)<self.spacing*.35]
                return (candidates[0],None,False) if len(candidates)==1 else None
            else:return None
        centers=np.asarray(centers,float)
        if self.anchor is not None and np.linalg.norm(centers[1]-self.anchor)>.4*self.spacing:return None
        self.spacing=np.linalg.norm(centers[2]-centers[0])/2
        return centers[1],centers,full
    def process(self,run,pose,mode,image,pipe,record,acquired,now=time.monotonic):
        key=(run,pose,mode)
        budget=.5 if mode==4 else .16
        if self.key!=key or acquired-self.last>budget:self.reset();self.key=key
        fresh=acquired>self.last
        self.last=acquired
        self.seq=(self.seq+1)&0xffffffff or 1
        self.reason='missing'
        def emit(status=0,ex=0,ey=0,angle=0,vx=0,vy=0,w=0,cx=0,cy=0,hwt=False):
            age=math.ceil((now()-acquired)*1000)
            if not 0<=age<=budget*1000:
                self.reason='age';status=0
            if not status:
                self.count=0;self.yaw_active=None;self.yaw_deadband_count=0
                vx=vy=w=0
            record.update(v9_reason=self.reason,v9_status=status,v9_age=age,v9_command=[vx,vy,w],
                          v9_error=[ex,ey,angle],v9_center=[cx,cy],v9_hwt=bool(hwt))
            return packet('O91',run,pose,self.seq,status,mode,max(age,0),
                          *(round(float(v)*1000) for v in (ex,ey,angle,vx,vy,w)),round(cx),round(cy),int(hwt))
        if not fresh or not (record.get('calibration_verified') or record.get('alignment_response_ready')):return emit()
        if mode==4:
            if not self.top or not self.base or self.base[0]!=run:
                self.anchor=None
                self.reason='need_top_calibration_or_base';return emit()
            if list(image.shape[1::-1])!=self.top['size']:self.reason='top_size';return emit()
            target=np.asarray(self.top['target'])
            planar=np.asarray(self.top['planar'])
            ref=self.top['yaw']
            found=material(image,self.colors,self.base[1],self.top,self.anchor)
        else:
            target=np.asarray(pipe.target)
            planar=np.asarray(pipe.planar)
            ref=pipe.target_yaw
            found=self.rings(image,record)
        if found is None:
            self.anchor=None
            return emit()
        center,line,full=found
        self.anchor=np.asarray(center)
        err=center-target
        ang=0 if line is None else (yaw(line)-ref+90)%180-90
        hwt=mode==4 and line is None
        try:
            # `planar` maps body millimetres to native image pixels. Use its
            # inverse for the physical XY acceptance gate; raw pixel thresholds
            # change with camera resolution and calibration.
            body_error_mm=np.linalg.solve(planar,err)
        except (ValueError,np.linalg.LinAlgError):
            self.reason='calibration'
            return emit()
        xy_error_mm=float(np.linalg.norm(body_error_mm))
        if not np.isfinite([*body_error_mm,xy_error_mm,*err,ang]).all():
            self.reason='calibration'
            return emit()

        complete_geometry=bool(full and (line is not None or hwt))
        position_ok=xy_error_mm<=XY_TOLERANCE_MM+1e-9
        pixel_lock_ok=float(np.max(np.abs(err)))<=FIRMWARE_LOCK_MAX_PX
        position_control_done=position_ok and pixel_lock_ok
        yaw_ok=abs(ang)<=YAW_EXIT_DEG
        ok=complete_geometry and position_control_done and yaw_ok
        self.count=self.count+1 if ok else 0

        # XY has priority. While outside the 5 mm envelope, command translation
        # only; do not spend motion correcting angle before position is settled.
        right=forward=0.0
        w=0.0
        if not position_control_done:
            self.yaw_active=None
            self.yaw_deadband_count=0
            right,forward=-body_error_mm
        elif not complete_geometry or (line is None and not hwt):
            # Do not retain a yaw latch across incomplete/reacquired geometry.
            self.yaw_active=None
            self.yaw_deadband_count=0
        elif line is not None:
            yaw_abs=abs(ang)
            if self.yaw_active is None:
                # Seed an unknown latch from the final gate so a 1.0..1.5 deg
                # initial error cannot sit forever in the hysteresis band.
                self.yaw_active=yaw_abs>YAW_EXIT_DEG
            elif self.yaw_active and yaw_abs<=YAW_EXIT_DEG:
                self.yaw_active=False
                self.yaw_deadband_count=0
            elif not self.yaw_active and yaw_abs>=YAW_ENTER_DEG:
                self.yaw_active=True
                self.yaw_deadband_count=0
            elif not self.yaw_active and yaw_abs>YAW_EXIT_DEG:
                # The final gate is tighter than the normal entry threshold.
                # Re-enter only after three fresh full observations in the
                # deadband; this avoids both permanent 1.0..1.5 deg stalls and
                # frame-to-frame chatter.
                self.yaw_deadband_count+=1
                if self.yaw_deadband_count>=YAW_DEADBAND_RETRY_FRAMES:
                    self.yaw_active=True
                    self.yaw_deadband_count=0
            else:
                self.yaw_deadband_count=0
            if self.yaw_active:
                w=float(np.clip(-2*ang/float(pipe.response[2,2]),-8,8))

        v=np.array([forward,-right],dtype=float)
        length=float(np.linalg.norm(v))
        if length:
            speed=min(55,max(8,.8*length+.7*max(0,length-30)),length/.5)
            v*=speed/length
        if not np.isfinite([*v,w,*body_error_mm,xy_error_mm,*err,ang]).all():
            self.reason='calibration'
            return emit()

        record['v9_error_xy_mm']=xy_error_mm
        record['v9_final_frames']=self.count
        if self.count>=FINAL_LOCK_FRAMES:
            self.reason='locked'
            return emit(1,*err,ang,*v,w,*center,hwt)
        if not full:
            self.reason='approach'
        elif not position_ok:
            self.reason='xy'
        elif not pixel_lock_ok:
            self.reason='pixel_lock'
        elif line is not None and not yaw_ok:
            self.reason='yaw' if self.yaw_active else 'yaw_confirm'
        elif ok:
            self.reason='confirm'
        else:
            self.reason='full'
        return emit(2,*err,ang,*v,w,*center,hwt)

def calibrate(samples):
    """Rows [right_mm,forward_mm,u,v]. Include zero pose and independent displacements."""
    a=np.asarray(samples['samples'],float)
    design=np.column_stack((a[:,:2],np.ones(len(a))))
    coef,_,rank,_=np.linalg.lstsq(design,a[:,2:4],rcond=None)
    if rank!=3 or np.linalg.matrix_rank(coef[:2])!=2:raise ValueError('需两个独立方向和基准点')
    return dict(size=samples['size'],target=coef[2].tolist(),planar=coef[:2].T.tolist(),
                diameter_px=float(samples['diameter_px']),yaw=yaw(samples['row']),
                rms_px=float(np.sqrt(np.mean((design@coef-a[:,2:4])**2))))
if __name__=='__main__':
    import sys
    result=calibrate(json.loads(Path(sys.argv[1]).read_text(encoding='utf8')))
    with Path(sys.argv[2]).open('x',encoding='utf8') as out:json.dump(result,out,indent=2)
