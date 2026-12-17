"""Render the end of four completed simulations at the logged rate, from one common camera."""
import csv,sys,json
from pathlib import Path
import imageio_ffmpeg as ff
import mujoco as mj
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from studio_live import Studio,view

def export(root):
    groups=['PD','FF','CTC','NDO']
    poses=[];depth=[];names=[]
    for folder in groups:
        f=root/folder
        meta=json.loads((f/'config.json').read_text())
        names.append(meta['controller'])
        poses.append(np.load(f/'positions.npy'))
        rows=list(csv.DictReader((f/'dowels.csv').open()))
        depth.append([min(float(a['left_depth_mm']),float(a['right_depth_mm'])) for a in rows])
        assert len(poses[-1])==len(depth[-1])==len(poses[0])
        assert meta['initial_qpos_sha256']==json.loads((root/'PD/config.json').read_text())['initial_qpos_sha256']
    m=mj.MjModel.from_binary_path(str(root/'PD/scene.mjb'))
    d=mj.MjData(m)
    s=Studio(m,preview=False,hd=True);s.payload=True
    target=np.array([.45,.100,.101])
    eye=target+np.array([.121,-.415,.090])
    m.cam_fovy[1]=19.
    rotation=view(eye,target)[:3,:3].T.ravel()
    name=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',28,index=1)
    mono=ImageFont.truetype('/System/Library/Fonts/Menlo.ttc',22)
    def draw(j):
        canvas=Image.new('RGB',(1920,1080),'#101c27')
        pen=ImageDraw.Draw(canvas)
        for i in range(4):
            x=i%2*960;y=i//2*540
            d.qpos[:]=poses[i][j];mj.mj_forward(m,d)
            d.cam_xpos[1]=eye;d.cam_xmat[1]=rotation
            pic=next(s.render(d))
            canvas.paste(pic.crop((2,118,958,594)),(x+2,y+62))
            z=depth[i][j]
            z=round(z,2) if abs(z)>=.005 else 0.
            pen.text((x+26,y+30),names[i],fill='#f5f7fa',font=name,anchor='lm')
            pen.text((x+936,y+30),f'Min. pin depth   {z:6.2f} mm',fill='#b4dbe8',font=mono,anchor='rm')
        return canvas
    start=28*25
    dest=root/'insertion-1x.mp4'
    out=ff.write_frames(str(dest),(1920,1080),fps=25,codec='libx264',macro_block_size=1,
          output_params=['-threads','2','-preset','veryfast','-crf','17','-movflags','+faststart'])
    out.send(None)
    try:
        for j in range(start,len(poses[0])):
            pic=draw(j)
            out.send(pic.tobytes())
        pic.resize((1280,720),Image.Resampling.LANCZOS).save(root/'final.jpg',quality=94)
    finally:
        out.close();s.ctx.release()
    assert ff.count_frames_and_secs(str(dest))[0]==len(poses[0])-start
    print(dest)
if __name__=='__main__':export(Path(sys.argv[1]))
