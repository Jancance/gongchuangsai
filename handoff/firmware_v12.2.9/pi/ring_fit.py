"""Fit printed solid bands from visible arcs. All output in native pixels."""
import cv2
import numpy as np
from itertools import combinations

angle=np.arange(120)*np.pi/60
unit=np.column_stack((np.cos(angle),np.sin(angle)))

def circle(points):
    mean=points.mean(axis=0)
    q=points-mean
    x,y,k=np.linalg.lstsq(np.column_stack((2*q,np.ones(len(q)))),(q*q).sum(axis=1),rcond=None)[0]
    center=mean+[x,y]
    radii=np.linalg.norm(points-center,axis=1)
    return center,float(np.median(radii)),float(np.sqrt(np.mean((radii-np.median(radii))**2)))

def band(gray,start,spacing,ratio):
    # Search across the solid stroke, excluding the adjacent dashed strokes.
    target=spacing*ratio
    p=np.asarray(start,float)
    # Register a dark solid stroke before sampling. Occluded sectors then
    # have little influence on the seed even when Hough picked a dashed band.
    radius=round(target)
    half=radius+6
    cx,cy=np.rint(p).astype(int)
    x,y=cx-half-14,cy-half-14
    if min(x,y)<0 or cx+half+14>=gray.shape[1] or cy+half+14>=gray.shape[0]:return
    template=np.zeros((2*half+1,)*2,np.float32)
    for delta,weight in [(-4,1),(4,1),(0,-2)]:
        cv2.circle(template,(half,half),radius+delta,weight,2)
    patch=gray[y:cy+half+15,x:cx+half+15]
    scores=cv2.matchTemplate(patch.astype(np.float32),template,cv2.TM_CCOEFF)
    p=np.array(cv2.minMaxLoc(scores)[3],float)+[cx-14,cy-14]
    radii=np.arange(round(target)-9,round(target)+10,dtype=float)
    for i in range(3):
        xy=(p+unit[:,None,:]*radii[None,:,None]).astype(np.float32)
        v=cv2.remap(gray,xy,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=255).astype(float)
        score=np.minimum(v[:,:-8],v[:,8:])-v[:,4:-4]
        idx=score.argmax(1)
        good=score.max(1)>45
        if good.sum()<45:return
        pts=p+unit*radii[idx+4,None]
        center,r,rms=circle(pts[good])
        good &= abs(np.linalg.norm(pts-center,axis=1)-r)<3
        if good.sum()<45 or np.count_nonzero(good.reshape(12,10).any(1))<7:return
        p,r,rms=circle(pts[good])
    if abs(r-target)<=5 and rms<=2 and np.linalg.norm(p-start)<19:
        return p,2*r,rms,int(np.count_nonzero(good.reshape(12,10).any(1)))

def search(image,spacing,record):
    small=cv2.resize(image,(640,360),interpolation=cv2.INTER_AREA)
    gray=cv2.cvtColor(small,cv2.COLOR_BGR2GRAY)
    seeds=cv2.HoughCircles(gray,cv2.HOUGH_GRADIENT,1,spacing*.23,param1=100,param2=32,
                           minRadius=round(spacing*.064),maxRadius=round(spacing*.112))
    out=[]
    if seeds is not None:
        native=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
        for x,y,_ in seeds[0,:12]:
            q=band(native,np.array([x,y])*3-.5,spacing,.28)
            if q is not None:out.append(q)
    record['arc_candidates']=[[*p,d,rms,n] for p,d,rms,n in out]
    return sorted(out,key=lambda q:q[0][0])

def row(points,spacing,allow_pair):
    choices=[]
    for left,right in combinations(points,2):
        a,c=left[0],right[0]
        if not 1.85*spacing<=np.linalg.norm(c-a)<=2.15*spacing:continue
        if abs(c[1]-a[1])>.35*spacing:continue
        mid=(a+c)*.5
        inside=[q for q in points if np.linalg.norm(q[0]-mid)<.15*spacing]
        if len(inside)==1:
            b=inside[0]
            choices.append((np.array([a,b[0],c]),b[1],False))
        elif not inside and allow_pair and len(points)==2:
            choices.append((np.array([a,mid,c]),(left[1]+right[1])*.5,True))
    return choices[0] if len(choices)==1 else None
