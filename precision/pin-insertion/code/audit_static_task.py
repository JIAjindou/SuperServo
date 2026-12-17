"""Read closed Payload trial logs. Never called from planner."""
import json,csv,sys
from pathlib import Path
import mujoco as mj
import numpy as np
from servo_metrics import calculate
from audit_desktop_route import audit
import imageio_ffmpeg as ff
p=Path(sys.argv[1])
events=list(map(json.loads,open(p/'events.jsonl')))
assert events[-1]['event']=='end'
audit(p)
cfg=json.loads((p/'config.json').read_text())
m=mj.MjModel.from_binary_path(str(p/'scene.mjb'));d=mj.MjData(m)
gpu='card_variant' in cfg
name='gpu' if gpu else 'Twin'
poses=[]
for q in np.load(p/'positions.npy'):
    d.qpos[:]=q
    mj.mj_forward(m,d)
    poses.append(d.body(name).xpos.copy()*1000)
a=np.asarray(poses)
first=None;peak=0.;count=0
with open(p/'contact_substeps.csv') as fp:
    next(fp)
    for t,n,x in csv.reader(fp):
        count+=1
        if int(n) and first is None:first=float(t)
        peak=max(peak,float(x))
stats=calculate(p,.005,.25)
samples=sum(r['samples'] for r in stats if r['source']=='actual')
assert samples*cfg['substeps']==count
out=dict(success=events[-1]['success'],object=name,peak_lift_mm=float(a[:,2].max()-a[0,2]),first_fixture_contact_sim_s=first if first is not None else 'NA',max_overlap_mm=peak,samples=samples,substeps=count,route_sizes=[e['point_count'] for e in events if e['event']=='submission'],video=ff.count_frames_and_secs(str(p/'full.mp4')))
if not gpu:out['precision']=json.loads((p/'precision.json').read_text())
print(out)
(p/'inspection.json').write_text(json.dumps(out,indent=2))
