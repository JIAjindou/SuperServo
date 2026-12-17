"""Shareable 1080p cut. Only the two display cameras use the recorded pose."""
import sys,json
from pathlib import Path
import numpy as np,mujoco as mj
from PIL import Image,ImageDraw
import imageio_ffmpeg as ff
from studio_live import Studio,view

def smooth(a,b,t):
    x=np.clip((t-a)/(b-a),0.,1.)
    return x*x*x*(10+x*(-15+6*x))

def render(folder,proof=False):
    src=folder/'NDO'
    poses=np.load(src/'positions.npy')
    m=mj.MjModel.from_binary_path(str(src/'scene.mjb'))
    assert json.loads((src/'events.jsonl').read_text().splitlines()[-1])['event']=='end'
    d=mj.MjData(m)
    s=Studio(m,preview=False,hd=True)
    s.payload=True
    ctx=s.ctx
    s.buffers[0]=(ctx.simple_framebuffer((1920,1440),samples=4),ctx.simple_framebuffer((1920,1440)))
    def camera(idx,target,offset,fovy):
        eye=target+np.array(offset)
        d.cam_xpos[idx]=eye
        d.cam_xmat[idx]=view(eye,target)[:3,:3].T.ravel()
        m.cam_fovy[idx]=fovy
    mask=Image.new('L',(624,320))
    ImageDraw.Draw(mask).rounded_rectangle((0,0,623,319),radius=19,fill=255)
    def frame(j):
        t=j/25
        d.qpos[:]=poses[j]
        mj.mj_forward(m,d)
        a=smooth(4.6,13,t)
        b=smooth(12,38,t)
        c=smooth(36,42.4,t)
        point=(1-a)*np.array([.445,.009,.131])+a*np.array([.478,.144,.154-.048*b])
        offset=(1-a)*np.array([.84,-.52,.641])+a*np.array([.524-.197*b,-.513+.106*b,.441-.221*b+.033*c])
        camera(1,point,offset,28.6-1.1*a-3.3*b+1.8*c)
        p=d.body('Twin').xpos.copy()
        u=smooth(9.,15.,t)
        target=(1-u)*p+u*np.array([.45,.10,.102])
        target[2]=(1-u)*(p[2]+.005)+u*(.102+.46*max(p[2]-.130,0.))
        camera(0,target,[.082,-.417,.136-.060*u],20.8-2.4*u)
        frames=s.render(d)
        im=next(frames).crop((0,180,1920,1260))
        detail=next(frames).crop((12,120,948,600)).resize(mask.size,Image.Resampling.LANCZOS)
        frames.close()
        draw=ImageDraw.Draw(im,'RGBA')
        draw.rounded_rectangle((1246,31,1890,372),radius=27,fill=(5,15,24,160))
        im.paste(detail,(1256,40),mask)
        draw.rounded_rectangle((1255,39,1880,360),radius=20,outline=(219,232,243,225),width=3)
        return im
    if proof:
        sheet=Image.new('RGB',(1440,1080))
        for i,j in enumerate((0,110,143,188,229,286,367,485,740,901,980,len(poses)-1)):
            sheet.paste(frame(j).resize((480,270)),((i%3)*480,(i//3)*270))
        sheet.save(folder/'demo-proof.jpg',quality=93)
    else:
        dest=folder/'SuperServo-Dual-Pin-0.1mm.mp4'
        w=ff.write_frames(str(dest),(1920,1080),fps=25,codec='libx264',macro_block_size=1,
             output_params=['-threads','3','-preset','veryfast','-crf','16','-movflags','+faststart'])
        w.send(None)
        try:
            for j in range(len(poses)):
                im=frame(j)
                if j==688:im.resize((1280,720),Image.Resampling.LANCZOS).save(folder/'demo.jpg',quality=94)
                w.send(im.tobytes())
                if j%250==0:print(j,flush=True)
        finally:w.close()
        assert ff.count_frames_and_secs(str(dest))[0]==len(poses)
    ctx.release()
if __name__=='__main__':render(Path(sys.argv[1]),'--proof' in sys.argv)
