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
        for name,pos,axes in zip(VIEWS,['.88 0 1.42','1.60 0 .62','.66 -1.18 .75'],
                                ['0 1 0 -1 0 .33','0 1 0 -.25 0 1','1 .14 0 0 .36 1']):
            ET.SubElement(world,'camera',name=name,pos=pos,xyaxes=axes,fovy='47')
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

def observe(m,d):
    OUT.mkdir(parents=True,exist_ok=True)
    obs={'tcp':d.site('tcp').xpos.tolist(),'views':{}}
    frames=[]
    with mj.Renderer(m,H,W) as r:
        for name in VIEWS:
            i=m.camera(name).id
            f=H/2/np.tan(np.deg2rad(m.cam_fovy[i])/2)
            cal=dict(K=[[f,0,(W-1)/2],[0,f,(H-1)/2],[0,0,1]],
                     R=(d.cam_xmat[i].reshape(3,3)*[1,-1,-1]).tolist(),
                     origin=d.cam_xpos[i].tolist())
            obs['views'][name]=cal
            r.update_scene(d,camera=name)
            r.disable_depth_rendering()
            rgb=r.render()
            frames.append(rgb)
            png(OUT/(name+'.png'),rgb)
            r.enable_depth_rendering()
            depth=r.render()
            np.save(OUT/(name+'.npy'),depth)
            if name=='top':
                # Provide a compact grid of visible world coordinates for a text planner.
                grid=[[u,v,*unproject(cal,depth,u,v)] for v in range(0,H,10) for u in range(0,W,10)]
                np.savetxt(OUT/'top_xyz.csv',grid,delimiter=',',header='u,v,x,y,z',comments='',fmt='%.5f')
    png(OUT/'views.png',np.hstack(frames))
    (OUT/'observation.json').write_text(json.dumps(obs,indent=2))
    return obs


def replay(m,d,frames):
    import glfw
    import time
    if not glfw.init():
        raise RuntimeError('GLFW unavailable')
    width=min(1440,int(glfw.get_video_mode(glfw.get_primary_monitor()).size.width*.92))
    window=glfw.create_window(width,width//4,'Panda | 3D waypoint replay | Space pause | Esc exit',None,None)
    if not window:
        raise RuntimeError('Cannot open GLFW window')
    glfw.make_context_current(window)
    glfw.swap_interval(1)
    ctx=mj.MjrContext(m,100)
    sc=mj.MjvScene(m,maxgeom=1500)
    opt=mj.MjvOption()
    cam=mj.MjvCamera()
    cam.type=mj.mjtCamera.mjCAMERA_FIXED
    t=0
    last=time.perf_counter()
    paused=False
    def key(win,k,scan,action,mods):
        nonlocal paused
        if action==glfw.PRESS:
            if k==glfw.KEY_SPACE: paused=not paused
            if k==glfw.KEY_ESCAPE: glfw.set_window_should_close(win,True)
    glfw.set_key_callback(window,key)
    while not glfw.window_should_close(window):
        now=time.perf_counter()
        if not paused:
            t=(t+now-last)%(len(frames)*m.opt.timestep+1)
        last=now
        d.qpos[:]=frames[min(int(t/m.opt.timestep),len(frames)-1)]
        mj.mj_forward(m,d)
        w,h=glfw.get_framebuffer_size(window)
        for i,name in enumerate(VIEWS):
            cam.fixedcamid=m.camera(name).id
            mj.mjv_updateScene(m,d,opt,None,cam,7,sc)
            vp=mj.MjrRect(i*w//3,0,w//3,h)
            mj.mjr_render(vp,sc,ctx)
            mj.mjr_overlay(0,0,vp,name.upper(),' ',ctx)
        glfw.swap_buffers(window)
        glfw.poll_events()
    ctx.free()
    glfw.terminate()
