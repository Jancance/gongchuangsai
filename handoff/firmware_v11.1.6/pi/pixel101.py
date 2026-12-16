"""Native coordinates, no metric or angle calibration. Offline reference capture only."""
import argparse
import math
import numpy as np
import json
from pathlib import Path

def refs_for(refs,mode):
    ref=refs[str(mode)]
    w,h=ref['size']
    x,y=ref['target']
    a,b=ref['axes']
    if not (0<=x<w and 0<=y<h and sorted([(a-1)%2,(b-1)%2])==[0,1]
            and a in (1,2,3,4) and b in (1,2,3,4)):
        raise ValueError('Check native size, target and axes for mode '+str(mode))
    if mode!=1 and not ref['diameter_px' if mode==4 else 'spacing_px']>0:
        raise ValueError('Missing native spacing or diameter')
    return ref

def load_refs(path):
    refs=json.loads(Path(path).read_text(encoding='utf-8-sig'))
    for mode in (1,2,3):refs_for(refs,mode)
    # Only explicit null means the top reference is pending.
    if refs['4'] is not None:refs_for(refs,4)
    return refs

def observation_fields(run,pose,seq,mode,ref,center,age):
    values=[round(float(c)*1000) for c in (*(center if center is not None else (0,0)),*ref['target'])]
    return (run,pose,seq,int(center is not None),*values,*ref['axes'],mode,age)

def xy_tolerance_px(mode,stage=0):
    # OX2 stage 0/1 is coarse localization and stage 2 is full-ring refinement.
    if mode in (2,3):return 10.0 if stage==2 else 15.0
    return 10.0

def within(point,ref,tolerance_px=10.0):
    limit=round(float(tolerance_px)*1000)
    return all(abs(round(x*1000)-round(t*1000))<=limit for x,t in zip(point,ref['target']))

def build(mode,size,target,forward,right,edge=None):
    # Same target in three offline images: aligned, then displaced from aligned along +forward/+right.
    axes=[]
    for point in (forward,right):
        d=[a-b for a,b in zip(point,target)]
        axis=max(range(2),key=lambda i:abs(d[i]))
        if abs(d[0])==abs(d[1]):raise ValueError('Ambiguous pixel direction')
        axes.append(axis+1+(2 if d[axis]>0 else 0))
    r=dict(size=list(size),target=list(target),axes=axes)
    if mode in (2,3):r['spacing_px']=math.dist(edge,target)
    if mode==4:r['diameter_px']=2*math.dist(edge,target)
    return refs_for({str(mode):r},mode)

def stack_from_frame(config,size,center,edge):
    flat=refs_for(config,3)
    if list(size)!=flat['size']:raise ValueError('Use the native storage frame size')
    ref=dict(size=list(size),target=list(center),axes=list(flat['axes']),
             diameter_px=2*math.dist(edge,center))
    return refs_for({'4':ref},4)

def main():
    import cv2
    import numpy as np
    cli=argparse.ArgumentParser(description='Select the same physical centre in three saved native frames')
    cli.add_argument('mode',type=int,choices=range(1,5))
    cli.add_argument('frames',nargs='+',help='aligned, +forward, +right or one aligned top image for mode 4')
    cli.add_argument('--output',type=Path,default=Path(__file__).with_name('pixel101.json'))
    args=cli.parse_args()
    single=args.mode==4 and len(args.frames)==1
    if not single and len(args.frames)!=3:cli.error('Supply three frames or one mode-4 image')
    config=json.loads(args.output.read_text(encoding='utf-8-sig')) if args.output.exists() else {}
    if single and '3' not in config:cli.error('Mode 3 must be configured first')
    pts=[];size=None;edge=None
    for idx,name in enumerate(args.frames):
        im=cv2.imdecode(np.fromfile(name,dtype=np.uint8),cv2.IMREAD_COLOR)
        if im is None:raise ValueError(name)
        if size and size!=im.shape[1::-1]:raise ValueError('Use identical native sizes')
        size=im.shape[1::-1]
        def click(label):
            seen=[]
            cv2.namedWindow(label,cv2.WINDOW_NORMAL)
            cv2.setMouseCallback(label,lambda e,x,y,*a:seen.append((x,y)) if e==cv2.EVENT_LBUTTONDOWN else None)
            cv2.imshow(label,im)
            while not seen:
                if cv2.waitKey(20)==27 or cv2.getWindowProperty(label,cv2.WND_PROP_VISIBLE)<1:raise SystemExit('cancel')
            cv2.destroyWindow(label)
            return seen[0]
        pts.append(click(('Aligned','Forward','Right')[idx]+': click centre'))
        if idx==0 and args.mode!=1:edge=click('Click adjacent ring centre' if args.mode!=4 else 'Click left or right outer edge of middle top face')
    config[str(args.mode)]=(stack_from_frame(config,size,pts[0],edge) if single
                            else build(args.mode,size,*pts,edge=edge))
    args.output.write_text(json.dumps(config,indent=2),encoding='utf8')
    print(args.output,config[str(args.mode)])

if __name__=='__main__':main()

# Retain the existing raw ring estimator through the native centre fit only.
def _sample(image,x,y):
    # MATLAB pixel coordinates are1-based; the frame array is0-based.
    x=x-1;y=y-1
    valid=(x>=0)&(y>=0)&(x<image.shape[1]-1)&(y<image.shape[0]-1)
    result=np.full(x.shape,np.nan,dtype=float)
    xx=x[valid];yy=y[valid];ix=np.floor(xx).astype(int);iy=np.floor(yy).astype(int)
    dx=xx-ix;dy=yy-iy
    result[valid]=(image[iy,ix]*(1-dx)*(1-dy)+image[iy,ix+1]*dx*(1-dy)+
                   image[iy+1,ix]*(1-dx)*dy+image[iy+1,ix+1]*dx*dy)
    return result


def estimate_raw(frame_bgr,profile):
    if frame_bgr is None or frame_bgr.shape!=(1080,1920,3):
        raise ValueError('盘缘图像须为当前1920x1080原图')
    image=frame_bgr.astype(float)
    gray=.299*image[:,:,2]+.587*image[:,:,1]+.114*image[:,:,0]
    origin=np.asarray(profile['sampling_origin_px'],dtype=float)
    radius=float(profile['sampling_radius_px']);rr=np.arange(radius-100,radius+100.01,.5)
    angles=np.deg2rad(np.r_[np.arange(0,71,2),np.arange(110,181,2)])
    points=[]
    for angle in angles:
        x=origin[0]+rr*np.cos(angle);y=origin[1]+rr*np.sin(angle)
        z=_sample(gray,x,y);score=(z[:-16]+z[16:])/2-z[8:-8]
        score[~np.isfinite(score)]=-np.inf;index=int(np.argmax(score))
        if math.isfinite(float(score[index])):
            points.append((x[index+8],y[index+8]))
    if len(points)<=20:
        raise ValueError('固定盘缘有效采样不足；没有生成纠偏指令')
    points=np.asarray(points);keep=np.ones(len(points),dtype=bool)
    for _ in range(8):
        o=points[keep].mean(axis=0);q=points[keep]-o
        v=np.linalg.lstsq(np.c_[2*q,np.ones(len(q))],(q*q).sum(axis=1),rcond=None)[0]
        center=v[:2]+o;radius2=v[2]+np.dot(v[:2],v[:2])
        if radius2<=0 or not np.isfinite(radius2):raise ValueError('盘缘几何无有效解')
        radius=math.sqrt(radius2);error=np.linalg.norm(points-center,axis=1)-radius
        median=np.median(error[keep]);mad=np.median(np.abs(error[keep]-median))
        keep=np.abs(error-median)<max(1.5,3*1.4826*mad)
        if np.count_nonzero(keep)<3:raise ValueError('盘缘几何无有效解')
    return dict(center_px=center.tolist(),radius_px=radius,stable=True,
                fit_rms_px=float(np.sqrt(np.mean(error[keep]**2))))


def timed_packet(tag,fields):
    """Include the serial line time for the final ASCII frame, 115200 8N1."""
    from route9 import packet
    values=list(fields)
    for _ in range(4):
        wire=packet(tag,*values)
        age=fields[11]+math.ceil(len(wire)*10000/115200)
        if age==values[11]:return wire
        values[11]=age
    return packet(tag,*values)
