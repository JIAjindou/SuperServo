"""Dual Panda contact demo. SI units, free props, symbolic flames."""
import argparse
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / 'models/franka_emika_panda'
add = ET.SubElement
WICKS = (-.055, 0., .055)
def vec(v):
    return " ".join(map(str, v))

def geom(parent, name, shape, xyz, size, rgb, **opts):
    return add(parent, 'geom', name=name, type=shape, pos=vec(xyz), size=vec(size),
               rgba=rgb+' 1', **opts)

def wrist_rgb(w):
    hand=w.find(".//body[@name='Lhand']")
    add(hand,'camera',name='wrist',pos='.108 0 .055',xyaxes='0 -1 0 -.09 0 -.108',fovy='26')

def scene(builder=None):
    xml = ET.parse(ASSETS / 'panda.xml').getroot()
    xml.find('compiler').set('meshdir', str(ASSETS/'assets'))
    xml.find('option').set('timestep', '.002')
    xml.remove(xml.find('keyframe'))
    vis = add(xml, 'visual')
    add(vis, 'global', offwidth='960', offheight='540', fovy='40')
    add(vis, 'quality', shadowsize='2048', offsamples='4')
    add(vis, 'headlight', ambient='.42 .42 .45', diffuse='.52 .52 .52')
    world = xml.find('worldbody')
    for section in ('worldbody','contact','tendon','actuator','equality'):
        group = xml.find(section)
        for node in list(group):
            if section=='worldbody' and node.tag!='body':
                continue
            group.remove(node)
            for side, y in [('L',-.32),('R',.32)]:
                part = deepcopy(node)
                for sub in part.iter():
                    for a in ('name','body1','body2','joint','joint1','joint2','tendon'):
                        if a in sub.attrib:
                            sub.set(a,side+sub.get(a))
                if section=='worldbody':
                    part.set('pos',vec([0,y,0]))
                    hand = part.find(f".//body[@name='{side}hand']")
                    add(hand, 'site', name=side, pos='0 0 .1034', size='.001', rgba='0 0 0 0')
                group.append(part)
    actuators=xml.find('actuator')
    actuators[:]=sorted(actuators,key=lambda a:a.get('name'))
    xml.find('option').attrib.update(cone='elliptic',impratio='10')

    if builder is not None:
        return builder(xml,world)
    for side,pos in [('L','.385 -.27 .099'),('R','.35 .30 .1005')]:
        mount=add(world,'body',name=side+'tool',pos=pos)
        add(mount,'freejoint')
        if side=='L':
            geom(mount,'box','box',(0,0,0),(.06,.026,.019),'.72 .09 .05',mass='.045')
            geom(mount,'strip','box',(.026,0,.0195),(.032,.022,.0005),'.26 .10 .065',mass='.001')
        else:
            geom(mount,'stick','box',(0,-.064,0),(.0015,.104,.0015),'1 .73 .37',mass='.0011')
            geom(mount,'tip','sphere',(0,-.17,0),(.003,),'.8 .04 .04',mass='.00008')
    geom(world,'Lstand','box',(.385,-.27,.0395),(.072,.045,.0405),'.23 .32 .37')
    for j,y in enumerate([.33,.155]):
        geom(world,'rest'+str(j),'box',(.35,y,.049),(.027,.007,.05),'.23 .32 .37')
    geom(world,'bench','box',(.35,0,-.036),(1.8,2,.035),'.13 .20 .26')
    def cyl(name,x,y,z,r,h,col):
        geom(world,name,'cylinder',(x,y,z),(r,h),col)
    cyl('plate',.54,0,.012,.165,.012,'.37 .68 .73')
    cyl('cake',.54,0,.081,.134,.057,'.96 .56 .39')
    cyl('cream',.54,0,.082,.135,.009,'1 .91 .72')
    cyl('icing',.54,0,.142,.137,.009,'1 .92 .83')
    for i,t in enumerate(np.linspace(0,2*np.pi,32,endpoint=False)):
        x,y=.54+.122*np.cos(t),.122*np.sin(t)
        geom(world,f'pearl{i}','sphere',(x,y,.151),(.012,), '1 .87 .76' if i%4 else '.82 .045 .1')
    for i,(y,c) in enumerate(zip(WICKS,('.98 .24 .36','.1 .68 .7','1 .66 .11'))):
        cyl(f'wax{i}',.54,y,.184,.009,.033,c)
        cyl(f'wick{i}',.54,y,.222,.0015,.005,'.16 .08 .05')
    for i in range(4):
        fire = add(world,'body',name=f'fire{i}',mocap='true',pos='0 0 -1')
        for j,(r,h,z,c) in enumerate([(.010,.015,.012,'1 .33 .02'),(.006,.014,.021,'1 .83 .15')]):
            geom(fire,f'glow{i}_{j}','ellipsoid',(0,0,z),(r,r,h),c,contype='0',conaffinity='0')
    add(world.find(".//body[@name='Lhand']"),'site',name='tcp',pos='0 0 .1034',size='.001',rgba='0 0 0 0')
    from cameras import VIEWS
    for name,pos,axes in zip(VIEWS,['.88 0 1.42','1.60 0 .62','.66 -1.18 .75'],
                                ['0 1 0 -1 0 .33','0 1 0 -.25 0 1','1 .14 0 0 .36 1']):
            ET.SubElement(world,'camera',name=name,pos=pos,xyaxes=axes,fovy='47')
    import materials
    materials.style(xml,world)
    materials.props(xml,world,ASSETS.parent.parent/"assets")
    model=mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
    materials.paint(model)
    return model

