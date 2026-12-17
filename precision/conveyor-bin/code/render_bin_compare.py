"""Synchronised 25 Hz replay. Numbers are instantaneous Euclidean TCP errors."""
import sys,time,subprocess
from pathlib import Path
import mujoco as mj,numpy as np,imageio_ffmpeg as ff
from PIL import ImageDraw,ImageFont
from studio_live import Studio

def render(root):
    font=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',22)
    for key,label in [('NDO','CTC + NDO'),('CTC','CTC'),('FF','PD + FF'),('PD','PD')]:
        path=root/key
        for _ in range(180):
            if (path/'smoothness.csv').exists():break
            time.sleep(1)
        m=mj.MjModel.from_binary_path(str(path/'scene.mjb'))
        d=mj.MjData(m)
        if key=='NDO':studio=Studio(m,preview=True)
        x=np.loadtxt(path/'trajectory.csv',delimiter=',',skiprows=1,usecols=(4,5,6,13,14,15))
        err=np.linalg.norm(x[:,:3]-x[:,3:],axis=1)*1000
        video=ff.write_frames(str(path/'execution.mp4'),(768,576),fps=25,codec='libx264',output_params=['-threads','2','-preset','veryfast','-crf','17','-movflags','+faststart'])
        video.send(None)
        try:
            for i,q in enumerate(np.load(path/'positions.npy')):
                d.qpos[:]=q
                mj.mj_forward(m,d)
                im=next(studio.render(d))
                draw=ImageDraw.Draw(im)
                draw.rounded_rectangle((16,16,192,56),8,fill='#101c2b')
                draw.text((29,22),label,font=font,fill='#ffffff')
                if i*20<len(err):
                    draw.rounded_rectangle((535,16,750,56),8,fill='#101c2b')
                    draw.text((547,22),f'TCP   {err[i*20]:.3f} mm',font=font,fill='#7fe3ef')
                video.send(im.tobytes())
                if i==101:im.save(path/'close.png')
        finally:video.close()
        print(key,flush=True)
    inputs=[v for key in ('PD','FF','CTC','NDO') for v in ('-i',str(root/key/'execution.mp4'))]
    subprocess.run([ff.get_ffmpeg_exe(),'-loglevel','error','-y',*inputs,'-filter_complex','[0:v][1:v]hstack[a];[2:v][3:v]hstack[b];[a][b]vstack','-threads','3','-preset','veryfast','-crf','18','-movflags','+faststart',str(root/'compare.mp4')],check=True)

if __name__=='__main__':render(Path(sys.argv[1]))
