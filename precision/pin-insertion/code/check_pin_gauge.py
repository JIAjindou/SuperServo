"""Audit a finished experiment. This program never sends measurements to the UI."""
from pathlib import Path
import sys,json,numpy as np,mujoco as mj
from precision_fit import metrics
from tight_octagon import audit
from servo_log import table

def check(p):
    e=list(map(json.loads,(p/'events.jsonl').read_text().splitlines()))
    assert e[-1]['event']=='end'
    cfg=json.loads((p/'config.json').read_text())
    m=mj.MjModel.from_binary_path(str(p/'scene.mjb'))
    gap=cfg['clearance_mm']
    gaps=audit(m,gap)
    q=np.load(p/'positions.npy')
    d=mj.MjData(m)
    d.qpos[:]=q[0]
    mj.mj_forward(m,d)
    out={'trial':p.name,'measured_clearance_mm':[min(gaps),max(gaps)]}
    obs=[a for a in e if a['event']=='visual_gauge' and a['image_sim_s']==0 and a['reading']]
    for obs_i in obs:
        r=obs_i['reading']
        k=r['feature']
        b=d.body('Twin' if k=='face' else 'TwinDie')
        out[k+'_visual_xy_error_mm']=np.linalg.norm(np.asarray(r['xyz_mm'][:2])-b.xpos[:2]*1000)
    end=metrics(m,q,[('Twin',1)],gap)['Twin']
    out['last_13_frames']=end
    out['success']=e[-1]['success']
    rows=[]
    for event in e:
        if event['event'] not in ['reached','grip_command','end']:continue
        j=min(round(event['sim_s']*25),len(q)-1)
        d.qpos[:]=q[j];mj.mj_forward(m,d)
        err=(d.body('Twin').xpos-d.body('TwinDie').xpos)*1000
        tilt=np.rad2deg(np.arccos(np.clip(d.body('Twin').xmat[8],-1,1)))
        rows.append(dict(event=event['event'],kind=event.get('kind','NA'),sim_s=round(event['sim_s'],3),wall_s=round(event['wall_s'],3),frame_25hz=j,xy_mm=np.linalg.norm(err[:2]),height_error_mm=err[2]-100,tilt_deg=tilt,grip_mm=sum(q[j,7:9])*1000,tcp_z_mm=d.site('L').xpos[2]*1000))
    table(p/'waypoint_audit.csv',list(rows[0]),rows)
    out['retraction_mm']=rows[-1]['tcp_z_mm']-min((r['tcp_z_mm'] for r in rows if r['kind']=='open'),default=rows[-1]['tcp_z_mm'])
    (p/'gauge_audit.json').write_text(json.dumps(out,indent=2))
    print(out)
if __name__=='__main__':check(Path(sys.argv[1]))
