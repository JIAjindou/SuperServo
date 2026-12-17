"""Measure only the user-selected image feature from the calibrated cameras."""
import numpy as np
from visual_octagon import region

def measure(depth,front,side,cal,u,v):
    h,w=depth.shape
    def ray(cam,x,y):
        c=cal[cam]
        return c['R']@np.linalg.solve(c['K'],[x,y,1.])
    def project(cam,p):
        c=cal[cam]
        uv=c['K']@c['R'].T@(p-1000*c['origin'])
        return uv[:2]/uv[2]
    c=cal['top']
    r=round(h*.059)
    if not(r<=u<w-r and r<=v<h-r):return
    patch=depth[v-r:v+r+1,u-r:u+r+1]
    around=np.median(patch)
    recess=depth[v,u]>around+1
    if recess:
        try:x,y=region(patch>around+.25,r,r)
        except ValueError:return
        if min(x.min(),y.min())<=0 or max(x.max(),y.max())>=2*r:return
        if min(np.ptp(x),np.ptp(y))<10 or abs(np.ptp(x)-np.ptp(y))>3:return
        cx,cy=u-r+x.mean(),v-r+y.mean()
        mid=1000*c['origin']+ray('top',cx,cy)*around
        return dict(feature='rim',xyz_mm=mid.round(3).tolist())
    # Bound the selection so the ground plane cannot become a measured face.
    r=round(w*.34)
    x0,y0=max(u-r,0),max(v-r,0)
    a=depth[y0:v+r+1,x0:u+r+1]
    selected=abs(a-depth[v,u])<.05
    if selected.sum()>.4*a.size:return
    try:x,y=region(selected,u-x0,v-y0)
    except ValueError:return
    if min(x.min(),y.min())==0 or x.max()==a.shape[1]-1 or y.max()==a.shape[0]-1:return
    if np.ptp(x)<2*np.ptp(y) or np.ptp(y)<20:return
    plane=np.median(a[y,x])
    mid=1000*c['origin']+ray('top',x0+x.mean(),y0+y.mean())*plane
    result=dict(feature='face',xyz_mm=mid.round(3).tolist())
    spans=(np.array([np.ptp(x),np.ptp(y)])+1)*plane/c['K'][0,0]
    heights=[]
    for cam,img,axis in [('front',front,1),('side',side,0)]:
        near=mid.copy()
        origin=cal[cam]['origin']*1000
        near[axis]+=np.sign(origin[axis]-mid[axis])*spans[axis]/2
        i,j=project(cam,near)
        scale=project(cam,near-[0,0,spans.min()])[1]-j
        a,b=round(j+scale*.25),round(j+scale*.97)
        r=round(scale*.18)
        if not(0<a<b<h and r<i<w-r):return result
        diff=np.diff(np.asarray(img)[a:b,round(i)-r:round(i)+r].mean(axis=(1,2)))
        if len(diff)<5 or -diff.min()<8:return result
        line=ray(cam,i,a+diff.argmin()+.5)
        heights.append(origin[2]+line[2]*(near[axis]-origin[axis])/line[axis])
    if np.ptp(heights)<1.4:result['lower_z_mm']=np.round(heights,3).tolist()
    return result
