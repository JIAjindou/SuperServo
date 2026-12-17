"""Offline only. Compare the same approach instant just before the first rim collision."""
import csv,json,sys
import mujoco as mj
import numpy as np
from pathlib import Path
from precision_fit import metrics
from servo_log import table
from tight_octagon import audit

def verify(root,ref):
    cases={'PD':'PD','PD + FF':'FF','CTC':'CTC','CTC + NDO':'NDO'}
    rows=list(csv.DictReader((root/'paired.csv').open()))
    assert len(rows)==len(cases) and len(set(r['reference_hash'] for r in rows))==1
    from sky_insert import model
    cfg=json.loads((ref/'config.json').read_text())
    base=model(cfg['layout'],True,True,cfg['clearance_mm'])
    refq=np.load(ref/'positions.npy')[0]
    idx=int(np.ceil(25*min(float(r['first_contact_s']) for r in rows)))-1
    results=[]
    for r in rows:
        folder=root/cases[r['controller']]
        m=mj.MjModel.from_binary_path(str(folder/'scene.mjb'))
        q=np.load(folder/'positions.npy')
        gap=float(r['clearance_mm'])
        assert np.array_equal(q[0],refq)
        assert np.array_equal(m.body('TwinDie').pos,base.body('TwinDie').pos)
        assert np.array_equal(m.cam_pos,base.cam_pos) and np.array_equal(m.cam_quat,base.cam_quat)
        gaps=audit(m,gap)
        ev=[json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
        op=next(e['sim_s'] for e in ev if e['event']=='grip_command' and e['kind']=='open')
        last=metrics(m,q,[('Twin',1)],gap)['Twin']
        assert last['success']==(r['success']=='True')
        d=mj.MjData(m)
        d.qpos[:]=q[idx];mj.mj_forward(m,d)
        b=d.body('Twin')
        xy=np.linalg.norm((b.xpos-d.body('TwinDie').xpos)[:2])*1e3
        deg=np.degrees(np.arccos(np.clip(b.xmat[8],-1,1)))
        excess=metrics(m,[q[idx]],[('Twin',1)],gap)['Twin']['wall_excess_mm']
        x=np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=(13,14,15,28,29,-1))
        assert len(x)==int(r['samples']) and np.all(x[round(op*500):,-1]==255.)
        retreat=1e3*(x[-1,2]-x[round(op*500),2])
        results.append(dict(controller=r['controller'],min_gap_mm=min(gaps),max_gap_mm=max(gaps),sample_sim_s=idx/25,
            approach_xy_mm=xy,tilt_deg=deg,projected_wall_excess_mm=excess,first_contact_s=r['first_contact_s'],
            open_sim_s=round(op,3),retract_mm=retreat,**last))
        print(r['controller'],'at',idx/25,'XY',round(xy,4),'deg',round(deg,4),'excess',round(excess,4),'end XY',round(last['xy_mm'],5),'open',round(op,3),'withdraw',round(retreat,2),'success',last['success'])
    table(root/'pin_audit.csv',list(results[0]),results)
if __name__=='__main__':verify(*map(Path,sys.argv[1:]))
