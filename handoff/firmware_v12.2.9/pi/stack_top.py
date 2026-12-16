"""Fit the top surface using the original pickup HSV bands for every colour."""
import cv2
import numpy as np
from ring_fit import circle,unit

def interior(crop,mask,width):
    # When side and top touch, fit only edges supported by the coloured face.
    gray=cv2.GaussianBlur(cv2.cvtColor(crop,cv2.COLOR_BGR2GRAY),(5,5),1)
    seeds=cv2.HoughCircles(gray,cv2.HOUGH_GRADIENT,1,width*.65,param1=45,param2=28,
                           minRadius=round(.45*width),maxRadius=round(.55*width))
    if seeds is None:return
    edges=cv2.Canny(gray,22,45)
    for x,y,r in seeds[0]:
        p=np.array([x,y])
        radii=np.arange(round(r)-4,round(r)+5)
        coords=np.rint(p+unit[:,None,:]*radii[None,:,None]).astype(int)
        if np.any(coords<0) or np.any(coords>=[mask.shape[1],mask.shape[0]]):continue
        inside=np.rint(p+unit*(r*.75)).astype(int)
        if np.mean(mask[inside[:,1],inside[:,0]]>0)<.9:continue
        support=edges[coords[:,:,1],coords[:,:,0]]>0
        good=support.any(1)
        if good.sum()<72 or np.count_nonzero(good.reshape(12,10).any(1))<10:continue
        yield coords[np.arange(len(unit)),support.argmax(1)][good].astype(float)


def material(image,colors,ids,calib,prior=None,record=None):
    color=ids[1]
    width=calib['diameter_px']
    origin=np.asarray(prior if prior is not None else calib['target'])
    r=round(1.5*width)
    x,y=map(int,np.rint(origin))
    left,top=max(0,x-r),max(0,y-r)
    crop=image[top:y+r,left:x+r]
    if not crop.size:return
    hsv=cv2.cvtColor(crop,cv2.COLOR_BGR2HSV)
    mask=np.zeros(hsv.shape[:2],np.uint8)
    ranges=[]
    for band in colors[color]:
        lower=band['lower']
        ranges.append([lower,band['upper']])
        mask|=cv2.inRange(hsv,tuple(lower),tuple(band['upper']))
    if record is not None:
        record.update(stack_hsv=ranges,top_candidates=[],stack_roi=[left,top,x+r,y+r])
    choices=[]
    outlines=[]
    for c in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[-2]:
        if len(c)<5:continue
        _,(a,b),_=cv2.fitEllipse(c)
        if not .45*width<=max(a,b)<=1.45*width:continue
        u,v,w,h=cv2.boundingRect(c)
        if (min(a,b)<=.6*max(a,b) or cv2.contourArea(c)<=.65*np.pi*a*b/4 or
            min(u,v)<=0 or u+w>=mask.shape[1] or v+h>=mask.shape[0]):continue
        outlines.append(c[:,0,:].astype(float))
    if not outlines and cv2.countNonZero(mask)>width*width*.5:
        outlines.extend(interior(crop,mask,width))
        if record is not None:record['inside_colour_fit']=True
    for points in outlines:
        center,radius,rms=circle(points)
        residual=np.abs(np.linalg.norm(points-center,axis=1)-radius)
        keep=residual<=max(2,np.median(residual)*2)
        if keep.sum()<5:continue
        center,radius,rms=circle(points[keep])
        center+=[left,top]
        if record is not None:record['top_candidates'].append([*center,2*radius,rms])
        if not .9*width<=2*radius<=1.1*width or rms>width*.05:continue
        if prior is not None and np.linalg.norm(center-origin)>width*.5:continue
        choices.append(center)
    if len(choices)==1:return choices[0],None,True
