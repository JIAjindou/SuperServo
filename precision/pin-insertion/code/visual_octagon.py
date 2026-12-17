"""Local visual baseline. The only inputs are calibrated images and the TCP position."""
import numpy as np

def region(mask,u,v):
    h,w=mask.shape
    stack=[(int(u),int(v))]
    seen=set()
    while stack:
        i,j=stack.pop()
        if not (0<=i<w and 0<=j<h and mask[j,i]) or (i,j) in seen:continue
        seen.add((i,j))
        stack.extend(((i-1,j),(i+1,j),(i,j-1),(i,j+1)))
    if len(seen)<8:raise ValueError('Not enough visible surface')
    return np.array(sorted(seen)).T

def plan(top,side,depth,cal,tcp):
    # Identify the cyan part, then its flat top and the recess opposite it.
    red,green,blue=top.astype(float).transpose(2,0,1)
    v,u=np.where((blue>2.1*red)&(green>1.7*red)&(blue>80)&(green>.52*blue))
    if not len(u):raise ValueError("Cyan cap not visible")
    i,j=round(np.median(u)),round(np.median(v))
    U,V=region(abs(depth-depth[j,i])<.8,i,j)
    def unproject(u,v,d):
        origin,R,f=cal['top']
        return origin+R@np.array([u-239.5,179.5-v,-f])*d/f
    x,y,h=unproject(U.mean(),V.mean(),np.median(depth[V,U]))
    # Use the central strip below the part. Select the largest recessed
    # component surrounded by a visible planar metal face.
    width=np.ptp(U)+1
    rows,cols=np.indices(depth.shape)
    strip=(abs(cols-i)<width)&(rows>j+width)
    face=np.percentile(depth[strip],5)
    spanned=(abs(depth-face)<.5)&strip
    rr,cc=np.where(spanned)
    u0,v0=round(np.median(cc)),round(np.median(rr))
    inside=(depth>face+1)&(rows>=rr.min())&(rows<=rr.max())&strip
    yy,xx=np.where(inside)
    k=np.argmin((xx-u0)**2+(yy-v0)**2)
    A,B=region(inside,xx[k],yy[k])
    if np.ptp(A)>width or np.ptp(B)>width:raise ValueError('Unclear recess')
    tx,ty,lip=unproject(A.mean(),B.mean(),np.median(depth[spanned]))
    # Locate the lower edge of the cap in the fixed side camera. Use the
    # observed part width to project the visible face rather than the axis.
    origin,R,f=cal['side']
    diameter=width*np.median(depth[V,U])/cal['top'][2]
    front=np.array([x,y-diameter/2,h])
    p=R.T@(front-origin)
    u=round(239.5-f*p[0]/p[2])
    v=round(179.5+f*p[1]/p[2])
    radius=max(1,round(-f*diameter/p[2]*.24))
    brightness=side[:,u-radius:u+radius,1].mean(axis=1)
    span=round(-f*diameter/p[2])
    edges=np.diff(brightness)
    row=v+span//4+np.argmin(edges[v+span//4:v+span])+.5
    ray=R@np.array([u-239.5,179.5-row,-f])
    lower=origin[2]+ray[2]*(front[1]-origin[1])/ray[1]
    if not 0<h-lower<diameter*1.5:raise ValueError('Invalid side silhouette')
    grip=(h+lower)/2
    release=lip+(grip-lower)
    cruise=max(h,lip)+diameter*3
    path=[]
    prev=np.array(tcp)*1000
    for target,action,speed in [
            ((x,y,cruise),'stop',275),((x,y,grip),'close',200),
            ((x,y,cruise),'stop',225),((tx,ty,cruise),'stop',240),
            ((tx,ty,release+diameter),'stop',170),((tx,ty,release),'open',55),
            ((tx,ty,cruise),'stop',215)]:
        delta=np.linalg.norm(prev-target)
        time=max(.5,1.875*delta/speed,np.sqrt(5.78*delta/1400))
        path.append((*target,np.ceil(time*100)/100,action))
        prev=np.array(target)
    if sum(p[3] for p in path)>14:raise ValueError('Motion time budget')
    return '\n'.join(' '.join(map(str,row)) for row in path)
