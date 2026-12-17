"""Convex machined profiles. Coordinates and normal clearances in mm."""
import numpy as np
from world import add,vec
profiles=[
 np.array([[23,0],[11,20],[-11,20],[-23,0],[-11,-20],[11,-20]],float),
 np.array([[20,9],[9,20],[-9,20],[-20,9],[-20,-9],[-9,-20],[9,-20],[20,-9]],float),
 np.array([[20,3],[3,20],[-20,20],[-20,-20],[20,-20]],float)]
def clip(poly,n,h):
    out=[]
    for a,b in zip(poly,np.roll(poly,-1,axis=0)):
        u,v=a@n-h,b@n-h
        if u<=0:out.append(a)
        if (u>0)!=(v>0):out.append(a+(b-a)*u/(u-v))
    return np.array(out)

def build(asset,part,die,i,tag,gap):
    def prism(body,poly,z0,z1,mat,label,paint=False):
        vertices=[[x,y,z] for z in (z0,z1) for x,y in poly]
        key=part.get('name')+label
        add(asset,'mesh',name=key,vertex=vec(np.array(vertices).flatten()*.001))
        opt=dict(mass='0',contype='0',conaffinity='0') if paint else {}
        add(body,'geom',type='mesh',mesh=key,name=key,material=mat,density='2700',**opt)
    p=profiles[i]
    pin=p*.65
    prism(part,p,0,30,'mill','Cap')
    prism(part,pin,-26,0,'mill','0')
    prism(part,p*1.001,23,26,tag,'band',True)
    prism(part,p*.88,30,30.08,'bolt','rim',True)
    prism(part,p*.78,30.08,30.16,tag,'inlay',True)
    prism(part,p*.55,30.16,30.24,'tool','face',True)
    if die is None:return
    hole=np.array([[-53,-53],[53,-53],[53,53],[-53,53]],float)
    for j,(a,b) in enumerate(zip(pin,np.roll(pin,-1,axis=0))):
        n=(b-a)[::-1]*[1,-1]
        n/=np.linalg.norm(n)
        h=n@a+gap
        prism(die,clip(hole,-n,-h),68,100,'mill','wall'+str(j))
        hole=clip(hole,n,h)
