"""Post-process stored pin trials only. Use a 25 Hz simulation timebase."""
from pathlib import Path
import json,sys,csv,subprocess
import imageio_ffmpeg as ff
from PIL import Image,ImageDraw
from render_jog_inputs import font,panel,tick
def writer(out,wh):
    stream=ff.write_frames(str(out),wh,fps=25,macro_block_size=1,codec='libx264',output_params=['-threads','2','-preset','veryfast','-crf','21','-movflags','+faststart'])
    stream.send(None)
    return stream
def read(path,wh):
    it=ff.read_frames(str(path),input_params=['-threads','1'])
    assert next(it)['size']==wh
    try:
        for b in it:yield Image.frombytes('RGB',wh,b)
    finally:it.close()
def compare(dst,folders):
    count=0
    w=writer(dst,(1536,1152))
    try:
        for root in folders:
            cfg=json.loads((root/'PD/config.json').read_text())
            for im in read(root/'pin-alignment.mp4',(1536,1152)):
                d=ImageDraw.Draw(im)
                d.rounded_rectangle((605,562,931,588),9,fill='#101c2b')
                d.text((768,575),f"Layout {cfg['layout']}   /   {cfg['clearance_mm']:.2f} mm   /   1×",font=font(19,'bold'),fill='#f2f6fb',anchor='mm')
                w.send(im.tobytes());count+=1
    finally:w.close()
    assert ff.count_frames_and_secs(str(dst))[0]==count
    print(dst,count)
def keyboard(dst,p):
    events=list(map(json.loads,(p/'events.jsonl').read_text().splitlines()))
    assert events[-1]['event']=='end'
    presses=[e for e in events if e['event']=='jog_input']
    assert presses and all(e['source']=='keyboard' for e in presses)
    commands=[]
    rows=[]
    held=None
    for e in events:
        if e['event']=='press':
            assert held is None
            held=e
        elif e['event']=='release':
            assert held and held['key']==e['key']
            commands.append((tick(held['sim_s']),e['key'],tick(e['sim_s'])))
            rows.append((e['key'],held['sim_s'],e['sim_s'],held['wall_s'],e['wall_s']))
            held=None
        elif e['event']=='grip':
            commands.append((tick(e['sim_s']),e['kind'],None))
    assert held is None and len(presses)==len(commands)
    with (p/'buttons.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['key','start_sim_s','end_sim_s','start_wall_s','end_wall_s'])
        w.writerows(rows)
    end=tick(events[-1]['sim_s'])
    w=writer(dst,(1920,1080))
    try:
        for i,im in enumerate(read(p/'simulation-1x.mp4',(1440,1080))):
            t=min(20*i,end)
            keys=panel(False,sorted(commands),t,end)
            d=ImageDraw.Draw(keys)
            d.rectangle((12,63,478,129),fill='#0b151f')
            d.text((32,100),'Keyboard',font=font(38,'bold'),fill='#f2f6fb',anchor='lm')
            d.rectangle((171,564,464,602),fill='#0b151f')
            n=sum(1 for a,k,b in commands if b is None and a<=t)
            d.text((448,584),f'C / O    {n} inputs',font=font(20,'semi'),fill='#ffbf59',anchor='rm')
            for j,k in enumerate('WSADQE'):
                d.text((52+j%2*216,302+j//2*94),k,font=font(19,'mono'),fill='#a3b6c7',anchor='lm')
            target=Image.new('RGB',(1920,1080));target.paste(im);target.paste(keys,(1440,0))
            w.send(target.tobytes())
    finally:w.close()
    assert ff.count_frames_and_secs(str(dst))[0]==round(end/20)+1
    print(dst,'keys',len(rows),'grip',len(presses)-len(rows),'seconds',end/500)
if __name__=='__main__':
    if sys.argv[1]=='jog':keyboard(*map(Path,sys.argv[2:]))
    else:compare(Path(sys.argv[2]),list(map(Path,sys.argv[3:])))
