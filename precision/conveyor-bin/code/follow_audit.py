"""Retrospective only, compare jaw command with workpiece motion at 25 Hz."""
import sys,json,csv
from pathlib import Path
import mujoco as mj,numpy as np
from servo_log import table

def evaluate(p):
    events=[json.loads(x) for x in (p/'events.jsonl').read_text().splitlines()]
    m=mj.MjModel.from_binary_path(str(p/'scene.mjb'))
    d=mj.MjData(m)
    q=np.load(p/'positions.npy')
    states=[]
    for pose in q:
        d.qpos[:]=pose
        mj.mj_forward(m,d)
        states.append(np.array([d.site('L').xpos,d.body('Twin').xpos,d.body('Hex').xpos])*1000)
    a=np.array(states)
    with (p/'trajectory.csv').open() as f:trace=list(csv.DictReader(f))
    rows=[]
    for e in events:
        if e['event']!='grip_command' or e['kind']!='close':continue
        ix=min(len(a)-1,round(e['sim_s']*25))
        idx=1+np.argmin(np.linalg.norm(a[ix,1:,:2]-a[ix,0,:2],axis=1))
        part=['tcp','octagon','hex'][idx]
        lo=max(ix-2,0)
        v=(a[ix]-a[lo])/(.04*(ix-lo)) if ix>lo else np.zeros_like(a[ix])
        row=trace[min(len(trace)-1,round(e['sim_s']*500))]
        item=dict(time_s=e['sim_s'],part=part,tcp_vy_mm_s=float(row['actual_v_m_s_y'])*1000,
                  part_vy_prior80ms_mm_s=v[idx,1],xy_diff_nearest_frame_mm=np.linalg.norm(a[ix,0,:2]-a[ix,idx,:2]),
                  peak_rise_next2s_mm=a[ix:ix+51,idx,2].max()-a[0,idx,2])
        rows.append(item)
        print(item)
    if rows:table(p/'following.csv',list(rows[0]),rows)
if __name__=='__main__':evaluate(Path(sys.argv[1]))
