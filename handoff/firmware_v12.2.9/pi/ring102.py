"""Full-field three-ring search, then track ring 2 only in native coordinates."""
import itertools
import cv2
import numpy as np

FIT_CENTER_RMS_MAX_DETECT_PX=2.0

def outer_sectors(contour,center):
    delta=contour[:,0,:]-center
    bins=np.floor(np.arctan2(delta[:,1],delta[:,0])*6/np.pi).astype(int)%12
    return len(np.unique(bins))

def groups(gray,fine=False):
    edges=cv2.Canny(cv2.GaussianBlur(gray,(3,3),.8),60,160)
    sets=[]
    for c in sorted(cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)[-2],key=len,reverse=True)[:96]:
        if len(c)<12:continue
        center,(a,b),_=cv2.fitEllipse(c)
        if not 8<min(a,b)<=max(a,b)<min(gray.shape) or min(a,b)<.35*max(a,b):continue
        p=np.array(center)
        for g in sets:
            if np.linalg.norm(g[0][0]-p)<max(3,.035*max(a,b)):break
        else:
            g=[];sets.append(g)
        g.append((p,max(a,b),c))
    out=[]
    for g in sets:
        bands=[]
        for p,d,_ in sorted(g,key=lambda x:x[1]):
            if not bands or d-bands[-1][0]>max(1.25,.025*d):bands.append((d,[p]))
            else:bands[-1][1].append(p)
        if len(g)>=4 and len(bands)>=3:
            band_centers=np.array([np.median(points,axis=0) for _,points in bands])
            center=np.median(band_centers,axis=0)
            fit_rms=float(np.sqrt(np.mean(np.sum((band_centers-center)**2,axis=1))))
            center_quality=fit_rms<=FIT_CENTER_RMS_MAX_DETECT_PX
            full_quality=len(g)>=5 and len(bands)>=4 and center_quality
            if fine:
                outer=max(g,key=lambda q:q[1])
                center_quality=full_quality and outer_sectors(outer[2],center)>=10
            out.append((np.median([x[0] for x in g],axis=0),bands[-1][0],full_quality,
                        fit_rms,center_quality))
    return out[:12]

def detect(image,width,roi=None):
    h,w=image.shape[:2]
    x,y,r,b=roi or (0,0,w,h)
    piece=image[y:b,x:r]
    small=cv2.resize(piece,(width,round(width*(b-y)/(r-x))),interpolation=cv2.INTER_AREA)
    gray=cv2.cvtColor(small,cv2.COLOR_BGR2GRAY)
    scale=np.array([(r-x)/width,(b-y)/gray.shape[0]])
    return [((p+.5)*scale-.5+[x,y],d*scale[0],full,fit_rms,center_quality)
            for p,d,full,fit_rms,center_quality in groups(gray,roi is not None)]

def rows(points,width):
    for tri in itertools.combinations([p for p in points if p[2]],3):
        tri=sorted(tri,key=lambda v:v[0][0])
        a,b,c=[t[0] for t in tri]
        u,v=b-a,c-b
        span=np.linalg.norm(c-a)
        if (span>=width*.14 and all(.19*span<t[1]<.45*span for t in tri)
            and .85*np.linalg.norm(v)<=np.linalg.norm(u)<=1.15*np.linalg.norm(v)
            and abs(u[0]*v[1]-u[1]*v[0])<=.07*span*span and np.dot(u,v)>0):
            yield np.array([a,b,c])
