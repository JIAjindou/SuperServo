"""RGB-D observations, pixel backprojection and three synchronized cameras."""
import json
import struct
import zlib
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco as mj
import carry

OUT=Path('results/spatial')
VIEWS=['top','front','side']
W,H=480,360

def models_for(task):
    from compare import controllers
    models=controllers(scene(task))
    models['NDO']=models['CTC']
    return models

def scene(task='carry'):
    from scenarios import configure
    def setup(xml,world):
        carry.setup(xml,world)
        configure(world,task)
        mount(world)
    m=carry.scene(setup)
    if task=='payload':
        # Same finger drive for all payload runs, same aperture and force limits.
        m.actuator_gainprm[7,0]*=4
        m.actuator_biasprm[7,1:3]*=4
    carry.wood(m)
    return m

def png(path,a):
    def chunk(t,b):
        return struct.pack('>I',len(b))+t+b+struct.pack('>I',zlib.crc32(t+b))
    h,w,_=a.shape
    header=struct.pack('>IIBBBBB',w,h,8,2,0,0,0)
    pixels=zlib.compress(b''.join(b'\0'+row.tobytes() for row in a))
    path.write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',header)+chunk(b'IDAT',pixels)+chunk(b'IEND',b''))

def unproject(cal,depth,u,v):
    if not (0<=u<W and 0<=v<H):
        raise ValueError('pixel outside image')
    local=np.linalg.solve(cal['K'],[u,v,1])*depth[v,u]
    return np.array(cal['R'])@local+cal['origin']


def landmarks(cal,rgb,depth):
    """Centres of visible colour patches at reset. World mm, no body state."""
    r,g,b=rgb.astype(float).transpose(2,0,1)
    def centre(mask):
        v,u=np.where(mask)
        if len(u)<15:return 'occluded'
        uv=np.stack((u,v,np.ones(len(u))))
        pts=(cal['R']@(np.linalg.inv(cal['K'])@uv*depth[v,u])).T+cal['origin']
        z=np.percentile(pts[:,2],90)
        flat=pts[np.abs(pts[:,2]-z)<.002]
        return '%.1f  %.1f  %.1f'%tuple((flat.min(0)+flat.max(0))*500)
    return centre((r>90)&(r>3*g)&(r>3*b)),centre((g>70)&(g>2*r)&(g>1.4*b))


def gate_height(cal,rgb,depth):
    """Blue surface height in mm from visible pixels only."""
    r,g,b=rgb.astype(float).transpose(2,0,1)
    v,u=np.where((b>85)&(b>1.8*g)&(b>2*r))
    if len(u)<16:return None
    rays=np.linalg.solve(cal['K'],np.stack([u,v,np.ones(len(u))]))
    z=cal['origin'][2]+(cal['R'][2]@rays)*depth[v,u]
    return round(float(np.percentile(z,95))*1000)


def mount(world):
        for name,pos,axes in zip(VIEWS,['.88 0 1.42','1.60 0 .62','.66 -1.18 .75'],
                                ['0 1 0 -1 0 .33','0 1 0 -.25 0 1','1 .14 0 0 .36 1']):
            ET.SubElement(world,'camera',name=name,pos=pos,xyaxes=axes,fovy='47')
