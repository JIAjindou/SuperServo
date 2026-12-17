"""Offline MuJoCo regression fixtures. Never loaded by the experiment GUI."""
from tempfile import TemporaryDirectory
from pathlib import Path
import json
from challenges import STACKED,TUBES,HOLES,BRIDGE,PENS,CUP
from x5_session import Session

def transfer(src,dst,z,drop,h):
    return [(*src,h,4,'stop'),(*src,z,2.4,'close'),(*src,h,2.4,'stop'),
            (*dst,h,4.5,'stop'),(*dst,drop,2.4,'open'),(*dst,h,2.4,'stop')]

def check(task,root,mode='CTC'):
    s=Session(task,mode,'ROUTE','offline',1,folder=root)
    def wait(i):
        while s.arms[i].joint or s.arms[i].curve:s.step()
        for _ in range(150):s.step()
    def move(i,cmd):
        s.command(i,cmd)
        wait(i)
    def submit(i,lines,cmd='route'):
        text='\n'.join(' '.join(map(str,row)) for row in lines)
        s.command(i,cmd,[text,3])
    move(0,'ready')
    lines=[]
    if task in ('fill_pen_holder','narrow_pen_holder'):
        x,y=CUP
        move(1,'ready')
        submit(1,[(x+166,y,120,3,'stop'),(x+166,y,38,2,'close')])
        wait(1)
        for p,dx in zip(PENS,[27,9,-9,-27] if task=="narrow_pen_holder" else [29,10,-10,-29]):
            lines+=transfer(p,(x+dx,y),88,95,210)
    elif task=='insert_tubes':
        for a,b in zip(TUBES,HOLES):lines+=transfer(a,b,79,86,201)
    elif task=='stacked_bridge':
        for i,x in enumerate([-195,-95,-195,-95,-145]):
            lines+=transfer(STACKED[i],(x,-215),29 if i<4 else 17,[30,30,88,88,134][i],190)
        lines.append((-175,-180,220,3,'stop'))
    elif task=='build_bridge':
        for i,x in enumerate([-202,-98,-150]):
            lines+=transfer(BRIDGE[i],(x,-285),29 if i<2 else 17,30 if i<2 else 76,135)
    else:
        for y in [-238,-332]:
            for x in [-308,-232]:lines+=transfer((x,y),(x+230,y),28,32,115)
    # Correct the final retreat during the first grip hold.
    draft=lines.copy()
    draft[-1]=(*lines[-1][:2],lines[-1][2]+5,*lines[-1][3:])
    submit(0,draft)
    while not s.arms[0].dwelling:s.step()
    grip=s.arms[0].curve
    try:submit(0,[draft[1],*draft[1:]],'patch')
    except ValueError:pass
    else:raise AssertionError('Accepted a locked-row revision')
    submit(0,lines,'patch')
    assert s.arms[0].curve is grip and s.arms[0].closed
    wait(0)
    move(0,'home')
    if task in ('fill_pen_holder','narrow_pen_holder'):
        assert s.arms[1].closed and s.trace.masks[1]&16
        submit(1,[(x+166,y,38,1,'open'),(x+166,y,130,2,'stop')])
        wait(1)
        move(1,'home')
    if task=='fill_egg_holder':
        assert s.b.t.score==90,s.b.t.score
        move(1,'ready')
        arc=[(84,y,z,1,'stop') for y,z in [(-142,139),(-162,149),(-182,154),(-202,154),(-222,149),(-242,139),(-262,119),(-282,99)]]
        submit(1,[(140,-270,169,3,'stop'),(84,-122,169,5,'stop'),(84,-122,129,2,'close'),*arc,(84,-287,54,2,'open'),(84,-287,130,3,'stop')])
        wait(1)
        move(1,'home')
    for _ in range(1000):
        if s.b.t.score==100:break
        s.step()
    t=s.trace.extra
    print(task,s.b.t.score,t['new_routes'],t['route_revisions'],t['left_initial_waypoints'],flush=True)
    assert t['new_routes']=={'narrow_pen_holder':3,'fill_pen_holder':3,'fill_egg_holder':2}.get(task,1)
    assert t['route_revisions']==t['online_edits']==t['changed_points']==1
    assert t['left_initial_waypoints']==len(lines)
    assert t['route_submissions']==t['new_routes']+1
    s.trace.raw.close();s.trace.events.close()
    assert s.b.t.score==100
if __name__=='__main__':
    with TemporaryDirectory() as tmp:
        for name in ['stacked_bridge','narrow_pen_holder','insert_tubes','build_bridge','fill_pen_holder','fill_egg_holder']:check(name,Path(tmp))
