"""Interactive measurements on visible surfaces. All inputs are camera products.
No simulator handle, scene dimensions, object poses, motion commands or scoring.
"""
import numpy as np
from visual_octagon import region

def measure(depth,front,side,cal,u,v):
    h,w=depth.shape
    def project(name,xyz):
        c=cal[name]
        p=c['K']@c['R'].T@(xyz-1000*c['origin'])
        return p[:2]/p[2]
    def ray(name,x,y):
        c=cal[name]
        return c['R']@np.linalg.solve(c['K'],[x,y,1.])
    def top(x,y,z):
        return 1000*cal['top']['origin']+ray('top',x,y)*z
    # Estimate surrounding plane in a local window, then isolate the selected
    # connected patch. A recess is measured at the rim plane, not at its floor.
    r=round(h*.075)
    if not (r<=u<w-r and r<=v<h-r):return
    box=depth[v-r:v+r+1,u-r:u+r+1]
    plane=np.median(box)
    recess=depth[v,u]>plane+1
    if recess:
        mask=box>plane+.5
    elif depth[v,u]<plane-1:
        mask=abs(box-depth[v,u])<.65
    else:return
    try:x,y=region(mask,r,r)
    except ValueError:return
    if min(x.min(),y.min())<=0 or max(x.max(),y.max())>=2*r or min(np.ptp(x),np.ptp(y))<12:return
    if np.ptp([np.ptp(x),np.ptp(y)])>.18*max(np.ptp(x),np.ptp(y)):return
    if not recess:plane=np.median(box[y,x])
    centre=top(u-r+x.mean(),v-r+y.mean(),plane)
    result={'feature':'rim' if recess else 'face','xyz_mm':centre.round(3).tolist()}
    if recess:return result
    # The two fixed RGB views estimate the height of the visible shoulder by
    # intersecting each edge ray with the near face measured in TOP.
    heights=[]
    for name,img,axis,n in [('front',front,0,np.ptp(y)+1),('side',side,1,np.ptp(x)+1)]:
        c=cal[name]
        size=n*plane/cal['top']['K'][0,0]
        near=centre.copy()
        near[axis]+=np.sign(1000*c['origin'][axis]-near[axis])*size/2
        i,j=project(name,near)
        span=project(name,near-[0,0,size])[1]-j
        a,b=round(j+span*.25),round(j+span*1.12)
        l,q=round(i-span*.12),round(i+span*.12)
        if a<0 or b>h or l<0 or q>w or b-a<4 or q<=l:return result
        dif=np.diff(np.asarray(img)[a:b,l:q,:].mean(axis=(1,2)))
        if -dif.min()<7:return result
        vec=ray(name,i,a+np.argmin(dif)+.5)
        origin=c['origin']*1000
        heights.append(float(origin[2]+vec[2]*(near[axis]-origin[axis])/vec[axis]))
    if abs(heights[0]-heights[1])<=1.5:
        result['lower_z_mm']=list(np.round(heights,3))
    return result
