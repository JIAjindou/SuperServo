"""Dual-dowel comparison with synchronous, offline detail cameras. No commands are generated."""
import sys,json
from pathlib import Path
import numpy as np
import mujoco as mj
import imageio_ffmpeg as ff
from PIL import Image,ImageDraw,ImageFont
from studio_live import Studio,view

def render(root,proof=False):
    keys=['PD','FF','CTC','NDO']
    cfg=[json.loads((root/k/'config.json').read_text()) for k in keys]
    assert len({(c['reference_sha256'],c['initial_qpos_sha256'],c['clearance_mm']) for c in cfg})==1
    q=[np.load(root/k/'positions.npy') for k in keys]
    err=[]
    for k,rows in zip(keys,q):
        x=np.loadtxt(root/k/'trajectory.csv',delimiter=',',skiprows=1,usecols=(4,5,6,13,14,15))
        assert len(rows)==len(q[0])==1+(len(x)+19)//20
        err.append(1000*np.linalg.norm(x[:,:3]-x[:,3:],axis=1))
    m=mj.MjModel.from_binary_path(str(root/'PD/scene.mjb'))
    d=mj.MjData(m)
    studio=Studio(m,preview=False,hd=True)
    studio.payload=True
    def camera(idx,target,offset,angle):
        eye=target+np.array(offset)
        d.cam_xpos[idx]=eye
        d.cam_xmat[idx]=view(eye,target)[:3,:3].T.ravel()
        m.cam_fovy[idx]=angle
    title=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',30,index=1)
    digits=ImageFont.truetype('/System/Library/Fonts/Menlo.ttc',22)
    mask=Image.new('L',(390,202))
    ImageDraw.Draw(mask).rounded_rectangle((0,0,389,201),radius=12,fill=255)
    def panel(i,j):
        d.qpos[:]=q[i][j]
        mj.mj_forward(m,d)
        camera(1,np.array([.426,.065,.170]),[.81,-.43,.666],30)
        # The second camera is placed only in this offline rendering pass.
        # Frame the whole carried plate and both tips, then settle on the socket.
        p=d.body('Twin').xpos.copy()
        t=np.clip((j/25-9)/6,0.,1.)
        t=t*t*(3-2*t)
        center=(1-t)*p+t*np.array([.45,.10,.102])
        center[2]=(1-t)*(p[2]+.005)+t*(.102+.46*max(p[2]-.130,0.))
        camera(0,center,[.112,-.417,.136-.046*t],20.8-2*t)
        frames=studio.render(d)
        im=next(frames)
        detail=next(frames).crop((10,116,950,603)).resize(mask.size,Image.Resampling.LANCZOS)
        frames.close()
        draw=ImageDraw.Draw(im,'RGBA')
        draw.rounded_rectangle((16,16,268,110),radius=13,fill=(7,21,36,226))
        draw.text((34,43),cfg[i]['controller'],fill='#f7fbff',font=title,anchor='lm')
        # Raw TCP errors correspond to the beginning of each control tick.
        if j*20<len(err[i]):
            draw.text((34,83),f'TCP {err[i][j*20]:6.3f} mm',fill='#8de5e2',font=digits,anchor='lm')
        draw.rounded_rectangle((546,14,946,226),radius=16,fill=(4,17,29,220))
        im.paste(detail,(551,19),mask)
        draw.rounded_rectangle((550,18,941,221),radius=13,outline=(196,222,239,255),width=2)
        draw.rectangle((0,0,959,719),outline='#0b1b29',width=2)
        return im
    def frame(j):
        grid=Image.new('RGB',(1920,1440))
        for i in range(4):
            grid.paste(panel(i,j),(960*(i%2),720*(i//2)))
        return grid
    if proof:
        sheet=Image.new('RGB',(1440,1080))
        for i,j in enumerate((0,116,182,230,280,400,755,975,1059)):
            sheet.paste(panel(3 if i!=7 else 1,j).resize((480,360)),(480*(i%3),360*(i//3)))
        sheet.save(root/'inset-proof.jpg',quality=93)
    else:
        dest=root/'compare-inset.mp4'
        w=ff.write_frames(str(dest),(1920,1440),fps=25,codec='libx264',
             output_params=['-threads','3','-preset','veryfast','-crf','16','-movflags','+faststart'])
        w.send(None)
        try:
            for j in range(len(q[0])):
                im=frame(j)
                if j in (975,1059):
                    im.resize((1440,1080),Image.Resampling.LANCZOS).save(root/('compare-inset.jpg' if j==975 else 'inset-end.jpg'),quality=95)
                w.send(im.tobytes())
                if j%250==0:print(j,flush=True)
        finally:w.close()
        assert ff.count_frames_and_secs(str(dest))[0]==len(q[0])
    studio.ctx.release()
if __name__=='__main__':render(Path(sys.argv[1]),'--proof' in sys.argv)
