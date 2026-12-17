"""Display offline peg axis offsets on synchronized execution clips."""
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
import sys,json,csv
import numpy as np
import mujoco as mj
import imageio_ffmpeg as ff

def render(root):
    rows=list(csv.DictReader((root/'paired.csv').open()))
    output=root/'pin-alignment.mp4'
    assets=[]
    normal=ImageFont.truetype('/System/Library/Fonts/Avenir Next.ttc',20,index=2)
    bold=ImageFont.truetype('/System/Library/Fonts/Menlo.ttc',20,index=1)
    for mode,r in zip(['PD','FF','CTC','NDO'],rows):
        f=root/mode
        video=ff.read_frames(str(f/'execution.mp4'),input_params=['-threads','1'])
        assert next(video)['size']==(768,576)
        m=mj.MjModel.from_binary_path(str(f/'scene.mjb'))
        poses=np.load(f/'positions.npy')
        assets.append((r,m,mj.MjData(m),poses,video))
    nframes=len(assets[0][3])
    assert nframes and all(len(s[3])==nframes for s in assets)
    writer=ff.write_frames(str(output),(1536,1152),fps=25,codec='libx264',output_params=['-threads','3','-preset','veryfast','-crf','17','-movflags','+faststart'])
    writer.send(None)
    try:
        for j in range(nframes):
            canvas=Image.new('RGB',(1536,1152))
            for k,(row,m,d,q,v) in enumerate(assets):
                d.qpos[:]=q[j];mj.mj_forward(m,d)
                err=np.linalg.norm((d.body('Twin').xpos-d.body('TwinDie').xpos)[:2])*1000
                im=Image.frombytes('RGB',(768,576),next(v))
                g=ImageDraw.Draw(im)
                g.rounded_rectangle((455,13,754,59),10,fill='#101c2b')
                g.text((470,36),'Pin XY',font=normal,fill='#eaf1fa',anchor='lm')
                g.text((737,37),f'{err:.3f} mm',font=bold,fill='#64ecd0' if err<=float(row['clearance_mm']) else '#f7d399',anchor='rm')
                if j>=nframes-26:
                    ok=row['success']=='True'
                    g.rounded_rectangle((16,517,193,561),8,fill='#101c2b')
                    g.text((104,539),'SEATED' if ok else 'NOT SEATED',font=bold,fill='#64ecd0' if ok else '#ffb590',anchor='mm')
                canvas.paste(im,((k%2)*768,(k//2)*576))
            writer.send(canvas.tobytes())
            if j==nframes-3:canvas.save(root/'final.png')
    finally:
        for *_,v in assets:v.close()
        writer.close()
    assert ff.count_frames_and_secs(str(output))[0]==nframes
    print(output,flush=True)
if __name__=='__main__':
    for name in sys.argv[1:]:render(Path(name))
