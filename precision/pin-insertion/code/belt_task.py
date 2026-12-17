"""Finite travelling conveyor surface, driven with a velocity actuator. SI dynamics."""
import numpy as np
import mujoco as mj
import metal,world
from world import add,vec
from metal import metric
import polygon_parts
from fine_contact import configure

SPEED=.040
CLEARANCE_MM=1.0
NAMES=('Hex','Twin')
HORIZON=22.
INTERVAL=9.
def build(seed,clearance_mm=CLEARANCE_MM,*,wrist=False,collection=False):
    def belt(xml,w):
        if wrist:
            hand=w.find(".//body[@name='Lhand']")
            add(hand,'camera',name='wrist',pos='.108 0 .055',xyaxes='0 -1 0 -.09 0 -.108',fovy='26')
        asset=xml.find('asset')
        def box(body,xyz,dims,mat,name=None,paint=False):
            kw={'name':name} if name else {}
            if paint:kw.update(contype='0',conaffinity='0',mass='0')
            return add(body,'geom',type='box',pos=metric(xyz),size=metric(np.array(dims)*.5),material=mat,**kw)
        deck=add(w,'body',name='Conveyor',pos='.35 -2.2 .059')
        add(deck,'joint',name='travel',type='slide',axis='0 1 0',limited='false',damping='0')
        add(deck,'inertial',pos='0 0 0',mass='8',diaginertia='15 0.03 15')
        add(xml.find('actuator'),'velocity',name='drive',joint='travel',kv='250',forcerange='-60 60')
        surface=box(deck,(0,0,0),(152,6100,10),'bolt','rubber')
        surface.set('friction','1.1 .005 .0001')
        for side in (-1,1):
            box(w,(350+side*83,0,31),(12,6500,62),'tool')
            box(w,(350+side*83,0,62),(6,6500,1),'mill')
            for y in range(-3000,3001,100):
                box(deck,(side*64,y,5.05),(14,3,.1),'amber',paint=True)
        box(w,(350,0,25),(152,6500,50),'tool')
        if collection:
            tray=add(w,'body',name='Bin',pos=metric((565,-165,0)))
            box(tray,(0,0,5),(216,336,10),'bolt','bin_floor')
            for sign in (-1,1):
                box(tray,(104*sign,0,51),(8,336,82),'tool')
                box(tray,(0,164*sign,51),(200,8,82),'tool')
                box(tray,(104*sign,0,94),(8,336,4),'amber')
                box(tray,(0,164*sign,94),(200,8,4),'amber')
        for j,i in enumerate(np.random.default_rng(seed).permutation(2)):
            tag=('copper','blue')[i]
            part=add(w,'body',name=NAMES[i],pos=metric((350,-490-j*INTERVAL*SPEED*1000,90.1)))
            add(part,'freejoint')
            if collection:
                polygon_parts.build(asset,part,None,i,tag,None)
                continue
            die=add(w,'body',name=NAMES[i]+'Die',pos=metric((535,-185+155*i,0)))
            box(die,(0,0,34),(106,106,68),'tool')
            box(die,(0,0,60),(106.2,106.2,2),tag,paint=True)
            polygon_parts.build(asset,part,die,i,tag,clearance_mm)
            metal.die_details(die,i,tag,lambda body,xyz,dims,mat,visual:box(body,xyz,dims,mat,paint=visual))
        w.find("camera[@name='top']").attrib.update(pos='.42 -.14 1.22',fovy='35')
        if collection:w.find("camera[@name='top']").attrib.update(pos='.42 -.34 1.22',fovy='42')
        w.find("camera[@name='side']").attrib.update(pos='.58 -1.22 .57',xyaxes='1 0 0 0 .4 1',fovy='32')
    m=configure(world.scene(lambda xml,w:metal.scene(xml,w,True,indices=(),custom=belt)),64)
    if collection:return m
    from tight_octagon import audit
    for i,n in enumerate(NAMES):audit(m,clearance_mm,n,(6,8)[i])
    return m
