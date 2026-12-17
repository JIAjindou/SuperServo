"""Read-only scoring of closed dual-dowel trials and frozen controller replays."""
from pathlib import Path
import sys,csv,json,hashlib,filecmp
import numpy as np
import mujoco as mj
from paired_pin import commands,MODES
from servo_log import table
from servo_metrics import calculate
from double_pin import readout,score,SUBSTEPS
from double_verify import audit

def analyze(folder,method):
    cfg=json.loads((folder/'config.json').read_text())
    events=[json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    assert events[-1]['event']=='end' and cfg['double_pin'] and cfg['substeps']==SUBSTEPS
    meta=next(csv.DictReader((folder/'summary.csv').open()))
    ref=commands(folder)
    raw=np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=(2,4,5,6,13,14,15))
    fingers=np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=(29,30))*1000
    max_grip=fingers.sum(axis=1).max()
    in_range=bool(fingers.min()>=-1e-6 and fingers.max()<=40.000001)
    if cfg.get('finger_guard'):assert in_range
    err=np.linalg.norm(raw[:,1:4]-raw[:,4:],axis=1)*1000
    assert np.allclose(np.diff(raw[:,0]),.002,atol=1e-10)
    smooth=calculate(folder,.005,.25)[0]
    m=mj.MjModel.from_binary_path(str(folder/'scene.mjb'))
    gap=cfg['clearance_mm']
    audit(m,gap)
    q=np.load(folder/'positions.npy');d=mj.MjData(m)
    assert hashlib.sha256(q[0].tobytes()).hexdigest()==cfg['initial_qpos_sha256']
    assert len(q)==1+(len(raw)+19)//20
    scored=score(m,q[:len(raw)//20+1],gap)
    assert scored['success']==(meta['success']=='True')
    first=None;overlap=0.
    with (folder/'contact_substeps.csv').open() as fp:
        next(fp)
        for n,(t,num,depth) in enumerate(csv.reader(fp),1):
            if int(num) and first is None:first=float(t)
            overlap=max(overlap,float(depth))
    assert n==len(raw)*SUBSTEPS
    poses=[]
    for j,pos in enumerate(q):
        d.qpos[:]=pos
        mj.mj_forward(m,d)
        poses.append(dict(sim_s=min(j/25,len(raw)/500),plate_z_mm=d.body('Twin').xpos[2]*1000,**readout(m,d)))
    table(folder/'dowels.csv',list(poses[0]),poses)
    rise=max(r['plate_z_mm'] for r in poses)-poses[0]['plate_z_mm']
    # Last 25 Hz sample before a tip reaches the rim plane or touches the fixture.
    entry=next((j for j,r in enumerate(poses) if first is not None and r['sim_s']>=first),None)
    up=next((j for j,p in enumerate(poses) if max(p['left_depth_mm'],p['right_depth_mm'])<0),None)
    if up is not None:
        crossing=next((j for j in range(up+1,len(poses)) if max(poses[j]['left_depth_mm'],poses[j]['right_depth_mm'])>=0),None)
        if crossing is not None and (entry is None or crossing<entry):entry=crossing
    before=poses[entry-1] if entry else None
    opens=[e['sim_s'] for e in events if e['event']=='grip_command' and e['kind']=='open']
    return dict(method=method,controller=cfg['controller'],**scored,pre_entry_s=before['sim_s'] if before else 'NA',
        left_pre_mm=before['left_xy_mm'] if before else 'NA',right_pre_mm=before['right_xy_mm'] if before else 'NA',
        peak_lift_mm=rise,first_contact_s=first if first is not None else 'NA',overlap_mm=overlap,
        open_s=opens[-1] if opens else 'NA',tcp_rmse_mm=np.sqrt(np.mean(err**2)),peak_mm=err.max(),**smooth,
        **{k:v for k,v in meta.items() if k!='success'},substeps=n,reference_hash=hashlib.sha256(ref.tobytes()).hexdigest(),
        finger_guard=cfg.get('finger_guard',False),max_grip_mm=max_grip,within_finger_limits=in_range,
        clearance_mm=gap,max_pre_mm=max(before['left_xy_mm'],before['right_xy_mm']) if before else 'NA',
        max_final_mm=max(scored['left_xy_mm'],scored['right_xy_mm']))

def report(src,root):
    rows=[]
    source=json.loads((src/'config.json').read_text())
    reference=commands(src)
    start=np.load(src/'positions.npy')[0]
    for mode in MODES:
        folder=root/mode
        rows.append(analyze(folder,'replay'))
        assert np.array_equal(reference,commands(folder))
        assert np.array_equal(start,np.load(folder/'positions.npy')[0])
    settings={(r['finger_guard'],r['clearance_mm']) for r in rows}
    assert len(settings)==1
    if (source.get('finger_guard',False),source['clearance_mm']) in settings:
        rows.insert(0,analyze(src,'Skydive'))
        for f in ('contact_substeps.csv','positions.npy'):
            assert filecmp.cmp(src/f,root/'NDO'/f,shallow=False),f
    assert len({r['reference_hash'] for r in rows})==1
    table(root/'metrics.csv',list(rows[0]),rows)
    for row in rows:
        print(row['controller'],row['success'],row['left_pre_mm'],row['right_pre_mm'],row['left_depth_mm'],row['right_depth_mm'],row['overlap_mm'])
if __name__=='__main__':report(*map(Path,sys.argv[1:3]))
