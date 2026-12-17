from pathlib import Path
from dataclasses import replace
import csv
import numpy as np
from cameras import models_for
from live import Live
from route import parse

def run(m,delay,mode='CTC',rise=.155):
    l=Live(m,mode,task='dynamic')
    s=l.scenario
    s.rise=rise
    points=parse(Path(__file__).with_name('dynamic.txt').read_text())
    l.submit(points)
    edited=False
    rejected=''
    peak=0.
    while l.curve is not None:
        l.step()
        if delay is not None and not edited and s.onset is not None and l.d.time-s.onset>=delay:
            edited=True
            points[6]=replace(points[6],xyz=(490,0,555))
            before=l.reference()
            try:
                l.submit(points)
                assert np.allclose(before,l.reference())
            except ValueError as e:
                rejected=str(e)
        peak=max(peak,l.d.body('cube').xpos[2])
    if not l.error:
        for _ in range(125):l.step()
    return dict(mode=mode,rise_mm=round(rise*1000),delay_s=delay,edits=l.edits,
        hit=bool(s.gate_hit),success=bool(l.stable>=100 and not l.error),
        min_cube_gap_mm=round(s.clearance*1000,2),peak_mm=round(peak*1000,1),
        end_s=round(l.d.time,3),reason=l.error or rejected)

if __name__=='__main__':
    Path('results').mkdir(exist_ok=True)
    m=models_for('dynamic')['CTC']
    with open('results/dynamic.csv','w',newline='') as f:
        for i,(rise,delay) in enumerate([(0,None),(.155,None),(.155,1.),(.155,2.5),(.155,3.5),(.155,4.)]):
            row=run(m,delay,rise=rise)
            if not i:
                writer=csv.DictWriter(f,fieldnames=row)
                writer.writeheader()
            writer.writerow(row)
            f.flush()
            print(*row.values(),flush=True)
