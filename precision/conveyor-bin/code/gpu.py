"""Innerscene assemblies at native scale. Local coordinates in mm."""
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np,mujoco as mj
from world import add,scene,vec
from metal import metric
from PIL import Image
out=Path('results/pc')
assets=Path('assets/gpu').resolve()
def layout(i):return mj.MjModel.from_binary_path(str(out/f'{i}.mjb'))
def make(xml,w,seed=None):
    a=xml.find('asset')
    rng=np.random.default_rng(seed)
    xml.find('visual/global').attrib.update(offwidth='1600',offheight='1600')
    xml.find('visual/headlight').attrib.update(ambient='.45 .46 .47',diffuse='.42 .42 .42')
    add(w,'camera',name='top',pos='.43 -.06 1.1',xyaxes='1 0 0 0 1 0',fovy='35')
    def box(b,n,lo,hi,mass=0,visible=False):
        lo,hi=map(np.array,(lo,hi))
        add(b,'geom',type='box',name=n,pos=metric((lo+hi)/2),size=metric((hi-lo)/2),mass=str(mass),rgba='.17 .22 .27 1' if visible else '0 0 0 0',group='0' if visible else '3')
    def mesh(b,n):
        add(a,'mesh',name=n,file=str(assets/(n+'.obj')))
        add(b,'geom',type='mesh',mesh=n,name=n+'Visual',contype='0',conaffinity='0',mass='0',rgba='.41 .49 .55 1',group='2')
    box(w,'bench',(-900,-900,-40),(1500,900,0),visible=True)
    # native card axes to world: (-x,-z,-y)
    x,y=rng.uniform([402,-246],[423,-226])
    c=add(w,'body',name='gpu',pos=metric((x+152,y+28.285,166.23)),quat='0 0 1 -1')
    add(c,'freejoint')
    mesh(c,'card')
    box(c,'back',(2,-12,.7),(304,101,2.3),.096)
    box(c,'radiator',(14,-7,6.87),(300.4,100,46.37),.455)
    box(c,'housing',(11,-14.85,18.87),(305,101,54.87),.14)
    box(c,'boardcore',(.5,0,3.3),(268,101,4.87),.085)
    box(c,'io',(-.86,-4,0),(0,115.15,59.07),.041)
    for j,(l,r,end) in enumerate([(.5,43.8,108),(45.2,56.2,111.15),(56.2,58.1,105.65),(58.1,129.1,111.15),(130.5,268,108)]):
        box(c,'tab'+str(j),(l,101,3.28),(r,end,4.89),.001)
    rack=add(w,'body',name='rack',pos=metric((x,y,0)))
    box(rack,'foot',(-155,-40,0),(155,40,9),visible=True)
    for j,v in enumerate([-121,123]):
        box(rack,'rest'+str(j),(v-10,-34,9),(v+10,19,65.15),visible=True)
    u,v=rng.uniform([497,85],[517,102])
    # board local y goes right, x goes toward the viewer. Target PCIe x16 #4.
    b=add(w,'body',name='mainboard',pos=metric((u-185.395,v+67.34,24)),quat='1 0 0 -1')
    mesh(b,'board')
    board=np.load(assets/'board.npz')
    for name in ['Printed circuit board','PCIe slot armour (steel)','PCIe x1 slot 3','PCIe x16 slot 6','Chipset and M.2 heatsink','M.2 heatsink cover','Rear I/O cover','DIMM slot A1','DIMM slot B2','SATA ports','CPU socket housing','Rear I/O shield']:
        p=board[name]
        box(b,name,p.min(0),p.max(0))
    box(b,'base',(0,0,-24),(305,244,.6),visible=True)
    box(b,'floor',(63.54,111,2.21),(71.14,200,3.71))
    for j,(l,r) in enumerate([(63.54,66.39),(68.29,71.14)]):
        box(b,'rail'+str(j),(l,111,3.71),(r,200,13.46))
    for j,(l,r) in enumerate([(111,113),(184.45,186.34),(198,200)]):
        box(b,'stop'+str(j),(66.39,l,3.71),(68.29,r,13.46))
    box(b,'latch',(64.14,106.6,2.21),(70.54,111,11.21))
    return mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
def build(i):
    m=scene(make)
    mj.mj_saveModel(m,str(out/f'{i}.mjb'),None)
    d=mj.MjData(m)
    for j in range(2):d.qpos[j*9:j*9+9]=[0,-np.pi/4,0,-3*np.pi/4,0,np.pi/2,(-1)**j*np.pi/4,.04,.04]
    mj.mj_forward(m,d)
    with mj.Renderer(m,1600,1600) as r:
        r.update_scene(d,camera='top')
        Image.fromarray(r.render()).save(out/f'{i}.png')
        r.enable_depth_rendering()
        np.savez(out/f'{i}_rgbd.npz',depth=r.render(),cam=d.cam_xpos[0],f=800/np.tan(np.deg2rad(m.cam_fovy[0]/2)))
if __name__=='__main__':
    for i in (1,2,3):build(i)
