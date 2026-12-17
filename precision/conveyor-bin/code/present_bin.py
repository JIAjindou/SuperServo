"""Re-render recorded poses at simulation speed. No control or inference."""
from pathlib import Path
import sys,json
import numpy as np
import imageio_ffmpeg as ff
import mujoco as mj
from PIL import Image, ImageDraw
from studio_live import Studio
import belt_task
sys.path.append(str(Path(__file__).resolve().parent/'payload-route'))
from route import Point,optimize

def plan_versions(folder):
    # Use only the reference at submission and the points accepted at that time.
    x=np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=range(4,13))
    versions=[]
    for e in map(json.loads,(folder/'events.jsonl').read_text().splitlines()):
        if e['event'] not in ('route','revision'):continue
        t=round(e['sim_s']*500)
        j=e['first']-1
        pts=[Point(**p) for p in e['points'][j:]]
        start=t
        rem=None
        if e['event']=='revision':
            previous=versions[-1][1]
            if j<len(previous):
                rem=(previous[j][1]-t)/500
            else:
                # Appended while the gripper is opening.
                assert j==len(previous) and previous[-1][2].action=='open'
                start=previous[-1][1]+350
        curves=optimize(x[t].reshape(3,3),pts,.002,remaining=rem)
        pieces=[]
        for p,c in zip(pts,curves):
            stop=start+round(c.T*500)
            pieces.append((start,stop,p,c))
            start=stop+(350 if p.action in ('close','open') else 0)
        versions.append((t,pieces))
    # Check each version only up to the next accepted update.
    for i,(tick,pieces) in enumerate(versions):
        end=versions[i+1][0] if i+1<len(versions) else len(x)
        for a,b,p,c in pieces:
            if a>=end:break
            n=min(end,b)-a
            samples=np.array([c.at(k*.002)[0] for k in range(n)])
            np.testing.assert_allclose(samples,x[a:a+n,:3],rtol=0,atol=1e-9)
    return versions

def remaining(versions,t):
    pieces=next((ps for tick,ps in reversed(versions) if tick<=t),[])
    path=[]; marks=[]
    for a,b,p,c in pieces:
        if t>=b:continue
        path.extend(c.at(k*.002)[0] for k in range(max(t,a)-a,b-a,12))
        path.append(p.pos)
        marks.append(p.pos)
    return np.array(path),np.array(marks)

def draw_plan(im,m,d,path,marks):
    if not len(path):return
    for cam,xy in [(0,(0,0)),(1,(960,0)),(2,(0,720))]:
        xyz=(np.vstack([path,marks])-d.cam_xpos[cam])@d.cam_xmat[cam].reshape(3,3)
        f=360/np.tan(np.deg2rad(m.cam_fovy[cam])/2)
        uv=xyz[:,:2]*[-f,f]/xyz[:,2:]+[480,360]
        tile=im.crop((*xy,xy[0]+960,xy[1]+720))
        pen=ImageDraw.Draw(tile)
        line=list(map(tuple,uv[:len(path)]))
        pen.line(line,fill='#0b2b35',width=8,joint='curve')
        pen.line(line,fill='#47ebc0',width=4,joint='curve')
        for x,y in uv[len(path):]:
            pen.ellipse((x-7,y-7,x+7,y+7),fill='#153042',outline='#ffbf56',width=3)
        x,y=line[0]
        pen.ellipse((x-6,y-6,x+6,y+6),fill='#f2fffb',outline='#104e51',width=2)
        im.paste(tile,xy)

def render(folder,out,name):
    plans=plan_versions(folder) if name=='route' else []
    if (folder/'scene.mjb').exists():
        m=mj.MjModel.from_binary_path(str(folder/'scene.mjb'))
    else:
        cfg=json.loads((folder/'config.json').read_text())
        m=belt_task.build(cfg['layout'],None,wrist=True,collection=True)
    d=mj.MjData(m)
    studio=Studio(m,preview=False,hd=True)
    studio.payload=True
    def writer(fn):
        w=ff.write_frames(str(out/(fn+'.mp4')),(1920,1440),fps=25,codec='libx264',
            output_params=['-threads','3','-preset','veryfast','-crf','18','-movflags','+faststart'])
        w.send(None)
        return w
    clean=writer(name)
    overlay=writer('route-plan') if plans else None
    qpos=np.load(folder/'positions.npy')
    try:
        for i,q in enumerate(qpos):
            d.qpos[:]=q
            mj.mj_forward(m,d)
            im=Image.new('RGB',(1920,1440))
            for xy,view in zip([(960,0),(0,0),(0,720),(960,720)],studio.render(d)):
                im.paste(view,xy)
            clean.send(im.tobytes())
            if overlay:
                draw_plan(im,m,d,*remaining(plans,20*i))
                overlay.send(im.tobytes())
            if i in (0,137,279,len(qpos)-1):
                print(name,i,flush=True)
    finally:
        clean.close()
        if overlay:overlay.close()
if __name__=='__main__':
    for spec in sys.argv[2:]:
        name,path=spec.split('=',1)
        render(Path(path),Path(sys.argv[1]),name)
