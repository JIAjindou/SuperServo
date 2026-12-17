"""Render 25 Hz simulation-time Jog input videos from the original pose replays."""
from functools import lru_cache
import csv,json,sys,subprocess
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
import imageio_ffmpeg as ff

HZ=500
STEP=HZ//25
FLASH=180  # 360 ms visual signal for a discrete command, never a hold time
BG='#0b151f'
SURFACE='#192938'
EDGE='#344757'
WHITE='#f2f6fb'
DIM='#a3b6c7'
MINT='#56e1bf'
AMBER='#ffbf59'

def tick(s):
    return round(float(s)*HZ)

def load(folder):
    events=[json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    keys=[]
    grip=[]
    on=None
    for e in events:
        t=tick(e['sim_s'])
        if e['event']=='press':
            assert on is None
            on=(t,e['key'])
        elif e['event']=='release':
            assert on and on[1]==e['key'] and on[0]<t
            keys.append((*on,t))
            on=None
        elif e['event']=='grip':
            grip.append((t,e['kind'],None))
    assert on is None and events[-1]['event']=='end'
    assert grip==[(tick(e['sim_s']),e['kind'],None) for e in events if e['event']=='grip_command']
    with (folder/'buttons.csv').open() as f:
        assert keys==[(tick(r['start_sim_s']),r['key'],tick(r['end_sim_s'])) for r in csv.DictReader(f)]
    return sorted(keys+grip),tick(events[-1]['sim_s'])

@lru_cache(None)
def font(size,weight):
    name,index={'bold':('Avenir Next',0),'semi':('Avenir Next',2),'mono':('Menlo',0),'strong':('Menlo',1)}[weight]
    return ImageFont.truetype('/System/Library/Fonts/'+name+'.ttc',size,index=index)

def panel(fast,commands,t,end):
    im=Image.new('RGB',(480,1080),BG)
    draw=ImageDraw.Draw(im)
    def text(x,y,s,n,color=WHITE,wt='semi',anchor='lm'):
        draw.text((x,y),s,fill=color,font=font(n,wt),anchor=anchor)
    def rect(x,y,w,h,r,fill,edge=None):
        draw.rounded_rectangle((x,y,x+w-1,y+h-1),r,fill=fill,outline=edge,width=2)
    def label(k):
        return k.replace('-','−') if len(k)==2 else k.title()
    seen=[e for e in commands if e[0]<=t]
    held=next((e for e in reversed(seen) if e[2] is not None and t<e[2]),None)
    click=next((e for e in reversed(seen) if e[2] is None and t-e[0]<FLASH),None)
    draw.rectangle((0,0,1,1079),fill=EDGE)
    rect(32,30,6,24,3,MINT)
    text(51,43,'JOG   /   PD',23,MINT,'bold')
    text(448,43,'1× SIM',21,DIM,'strong','rm')
    text(32,100,'Faster presses' if fast else 'Standard presses',39,WHITE,'bold')
    text(32,156,f'{t/HZ:05.2f} s',26,WHITE,'strong')
    text(448,156,f'{end/HZ:.2f} s',22,DIM,'mono','rm')
    rect(32,184,416,5,2,EDGE)
    if t:rect(32,184,max(2,round(416*t/end)),5,2,MINT)
    count=sum(b is not None for a,k,b in seen)
    total=sum(b is not None for a,k,b in commands)
    text(32,234,'DIRECTION',20,DIM,'bold')
    text(174,234,f'{count:02d}/{total:02d}',23,MINT,'strong')
    text(448,234,f'{(t-held[0])/HZ:.2f} s' if held else 'Idle',22,MINT if held else DIM,'strong','rm')
    for i,key in enumerate(('X-','X+','Y-','Y+','Z-','Z+')):
        x=32+i%2*216
        y=264+i//2*94
        active=held and key==held[1]
        rect(x,y,200,80,13,MINT if active else SURFACE,None if active else EDGE)
        text(x+100,y+41,label(key),39,BG if active else WHITE,'strong','mm')
    text(32,584,'GRIPPER',20,DIM,'bold')
    clicked=sum(b is None for a,k,b in seen)
    text(448,584,f'{clicked} click'+('' if clicked==1 else 's'),21,AMBER if click else DIM,'semi','rm')
    for i,key in enumerate(('close','open')):
        x=32+i*216
        active=click and click[1]==key
        rect(x,613,200,80,13,AMBER if active else SURFACE,None if active else EDGE)
        ink=BG if active else AMBER
        for side in [-1,1]:
            offset=9 if not i else 15
            xx=x+44+side*offset
            draw.line((xx,665,xx,647,x+44+side*6,639,x+44+side*6,633),fill=ink,width=4)
        text(x+122,655,key.title(),30,BG if active else WHITE,'bold','mm')
    draw.line((32,729,448,729),fill=EDGE,width=2)
    text(32,770,'RECENT INPUTS',20,DIM,'bold')
    text(448,770,'DURATION',19,DIM,'bold','rm')
    for i,(a,k,b) in enumerate(reversed(seen[-5:])):
        y=826+51*i
        live=b is not None and t<b
        text(32,y,f'{a/HZ:06.3f}',20,DIM,'mono')
        text(165,y,label(k),24,AMBER if b is None else (MINT if live else WHITE),'bold')
        text(448,y,'Click' if b is None else f'{(min(b,t)-a)/HZ:.3f} s',21,AMBER if b is None else (MINT if live else WHITE),'mono','rm')
    return im

def render(name,folder,source,dest):
    commands,end=load(folder)
    n=end//STEP+1
    before=source/(name+'.mp4')
    after=dest/(name+'.mp4')
    assert before.resolve()!=after.resolve()
    assert ff.count_frames_and_secs(str(before))[0]==n
    args=[ff.get_ffmpeg_exe(),'-v','error','-y','-i',str(before),'-f','rawvideo','-pixel_format','rgb24',
          '-video_size','480x1080','-framerate','25','-i','pipe:0','-filter_complex',
          '[0:v]scale=1440:1080:flags=lanczos,setsar=1[views];[1:v]format=yuv420p[panel];[views][panel]hstack=shortest=1',
          '-an','-c:v','libx264','-threads','3','-crf','21','-preset','fast','-pix_fmt','yuv420p','-movflags','+faststart',str(after)]
    with subprocess.Popen(args,stdin=subprocess.PIPE) as proc:
        with proc.stdin as stream:
            for i in range(n):
                stream.write(panel(name=='jog-fast',commands,i*STEP,end).tobytes())
        if proc.wait():raise RuntimeError(name)
    assert ff.count_frames_and_secs(str(after))[0]==n
    print(name,len(commands),'inputs',n,'frames',after.stat().st_size,'bytes',flush=True)

if __name__=='__main__':
    data,source,dest=map(Path,sys.argv[1:])
    dest.mkdir(parents=True,exist_ok=True)
    render('jog-fast',data/'jog-3',source,dest)
