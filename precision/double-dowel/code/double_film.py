"""25 Hz post-trial presentation camera, purely from recorded joint and free-body poses."""
from pathlib import Path
import json,sys
import numpy as np
import mujoco as mj
import imageio_ffmpeg as ff
from studio_live import Studio,view
from PIL import Image

def render(folder,out,proof=False):
    m=mj.MjModel.from_binary_path(str(folder/'scene.mjb'))
    d=mj.MjData(m)
    poses=np.load(folder/'positions.npy')
    assert json.loads((folder/'events.jsonl').read_text().splitlines()[-1])['event']=='end'
    s=Studio(m,preview=False,hd=True)
    s.payload=True
    def camera(t):
        u=np.clip((t-5.5)/7,0,1);u=u**3*(10+u*(-15+6*u))
        v=np.clip((t-11)/20,0,1);v=v*v*(3-2*v)
        target=(1-u)*np.array([.42,-.028,.135])+u*np.array([.45,.10,.128-.03*v])
        offset=(1-u)*np.array([.42,-.78,.45])+u*np.array([.24-.085*v,-.52+.105*v,.244-.15*v])
        eye=target+offset
        return eye,view(eye,target)[:3,:3].T,30.-6*u-5*v
    def frame(j):
        d.qpos[:]=poses[j]
        mj.mj_forward(m,d)
        eye,R,fovy=camera(j/25)
        d.cam_xpos[1]=eye;d.cam_xmat[1]=R.ravel();m.cam_fovy[1]=fovy
        return next(s.render(d))
    if proof:
        grid=Image.new('RGB',(960,1080))
        for i,j in enumerate(np.linspace(0,len(poses)-1,6,dtype=int)):
            grid.paste(frame(j).resize((480,360)),(i%2*480,i//2*360))
        grid.save(out/'presentation.jpg',quality=93)
    else:
        dest=out/'demonstration-1x.mp4'
        w=ff.write_frames(str(dest),(960,720),fps=25,codec='libx264',
            output_params=['-threads','2','-preset','veryfast','-crf','16','-movflags','+faststart'])
        w.send(None)
        try:
            for i in range(len(poses)):w.send(frame(i).tobytes())
        finally:w.close()
        assert ff.count_frames_and_secs(str(dest))[0]==len(poses)
        print(dest,len(poses))
    s.ctx.release()
if __name__=='__main__':render(Path(sys.argv[1]),Path(sys.argv[2]),'--proof' in sys.argv)
