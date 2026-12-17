"""Run each controller from reset on the same accepted, frozen visual ROUTE.
Only the desired TCP references and grip commands enter the servo loop.
"""
import csv,sys,json,hashlib,filecmp
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import mujoco as mj
import numpy as np
from sky_insert import model
import arm,reach,servo_metrics
from compare import controllers
from servo_log import Trial,table
from fine_contact import Microsteps
from precision_fit import metrics
from tight_octagon import audit
from superservo.original.observer import NDO

MODES={'PD':'PD','FF':'PD + FF','CTC':'CTC','NDO':'CTC + NDO'}

def commands(folder):
    return np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=(*range(4,13),-1))

def run(src,root,mode,clearance=None):
    cfg=json.loads((src/'config.json').read_text())
    assert cfg['single_part'] and cfg['wrist_rgb'] and cfg['substeps']==64
    gap=cfg['clearance_mm'] if clearance is None else clearance
    assert np.isfinite(gap) and gap>0
    refs=commands(src)
    assert np.isfinite(refs).all()
    changes={round(x['sim_s']*500):x for x in map(json.loads,(src/'events.jsonl').read_text().splitlines()) if x['event']=='submission'}
    m=model(cfg['layout'],True,True,gap)
    gaps=audit(m,gap)
    d=mj.MjData(m)
    for i in range(2):
        d.qpos[i*9:i*9+9]=[0,-np.pi/4,0,-3*np.pi/4,0,np.pi/2,(-1)**i*np.pi/4,.04,.04]
        if i or mode in ('NDO','CTC'):
            axes=slice(i*8,i*8+7)
            m.actuator_gainprm[axes,0]=1
            m.actuator_biasprm[axes,:3]=0
            m.actuator_ctrllimited[axes]=False
    mj.mj_forward(m,d)
    folder=root/mode
    trial=Trial(folder,m,d,task=cfg['task'],controller=MODES[mode],layout=cfg['layout'],source=str(src),
                model_trace='complete',method='controller replay',observation='frozen Skydive references',speed=cfg['speed'],
                single_part=True,wrist_rgb=True,substeps=64,clearance_mm=gap,defer_hd=True,external_load_n=0,
                source_clearance_mm=cfg['clearance_mm'],measured_gaps_mm=gaps,
                reference_sha256=hashlib.sha256(refs.tobytes()).hexdigest())
    assert trial.config['initial_qpos_sha256']==cfg['initial_qpos_sha256']
    micro=Microsteps(m,folder)
    ctrl='CTC' if mode=='NDO' else mode
    local=controllers(reach.scene())[ctrl]
    h=mj.MjData(local)
    base=m.body('Llink0').pos
    stream=arm.motion(local,h,None,references=((c[:3]-base,c[3:6],c[6:9],c[9]) for c in refs),mode=ctrl)
    obs=NDO(.002,d.qvel[:7]) if mode=='NDO' else None
    mass=np.empty((local.nv,local.nv))
    ok=False
    trial.run()
    try:
        for k,c in enumerate(refs):
            if k in changes:
                trial.log('reference_update',source_kind=changes[k]['kind'],points=changes[k]['points'])
            h.qpos[:]=d.qpos[:9]
            h.qvel[:]=d.qvel[:9]
            mj.mj_forward(local,h)
            next(stream)
            d.ctrl[:8]=h.ctrl
            d.qfrc_applied[:9]=h.qfrc_applied
            d.qfrc_applied[9:16]=d.qfrc_bias[9:16]
            d.ctrl[15]=255
            if mode=='FF':m.actuator_biasprm[:7,0]=local.actuator_biasprm[:7,0]
            if obs:
                mj.mj_fullM(local,h,mass)
                d.ctrl[:7]-=obs.estimate
                tau_cmd=np.clip(d.ctrl[:7],*m.actuator_forcerange[:7].T)
            trial.before(c[:3],c[3:6],c[6:9],c[9])
            trial.after(micro.step(m,d))
            if obs:obs.update(mass[:7,:7],d.qvel[:7],tau_cmd-local.dof_damping[:7]*d.qvel[:7])
            mj.mj_forward(m,d)
        trial.stop()
        # Same final 13 sampled poses as Insert.finish(), excluding the partial frame.
        scores=metrics(m,trial.frames,[('Twin',1)],gap)
        (folder/'precision.json').write_text(json.dumps(scores,indent=2))
        ok=scores['Twin']['success']
    finally:
        micro.fp.close()
        trial.finish(ok)
    assert np.array_equal(commands(folder),refs)
    print(mode,ok,flush=True)

def report(src,root):
    rows=[]
    for mode,name in MODES.items():
        folder=root/mode
        cfg=json.loads((folder/'config.json').read_text())
        xyz=np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=(4,5,6,13,14,15))
        err=1000*np.linalg.norm(xyz[:,:3]-xyz[:,3:],axis=1)
        smooth=servo_metrics.calculate(folder,.005,.25)[0]
        m=mj.MjModel.from_binary_path(str(folder/'scene.mjb'))
        audit(m,cfg['clearance_mm'])
        poses=np.load(folder/'positions.npy')
        assert np.array_equal(commands(src),commands(folder))
        assert np.array_equal(poses[0],np.load(src/'positions.npy')[0])
        if mode=='NDO' and cfg['clearance_mm']==json.loads((src/'config.json').read_text())['clearance_mm']:
            assert np.array_equal(poses,np.load(src/'positions.npy'))
            assert hashlib.sha256((folder/'contact_substeps.csv').read_bytes()).hexdigest()==(src/'contact.sha256').read_text().strip()
        with (folder/'contact_substeps.csv').open() as f:
            next(f)
            n=0;first=None;overlap=0.
            for line in f:
                t,c,p=line.split(',')
                n+=1
                if int(c) and first is None:first=float(t)
                overlap=max(overlap,float(p))
        assert n==len(err)*64
        score=json.loads((folder/'precision.json').read_text())['Twin']
        final=metrics(m,poses,[('Twin',1)],cfg['clearance_mm'])['Twin']
        assert final['success']==score['success']
        with (folder/'summary.csv').open() as f:meta=next(csv.DictReader(f))
        rows.append(dict(controller=name,clearance_mm=cfg['clearance_mm'],rmse_mm=np.sqrt(np.mean(err**2)),peak_mm=err.max(),
                         **score,**smooth,first_contact_s=first if first is not None else 'NA',peak_overlap_mm=overlap,
                         substeps=n,sim_s=meta['task_sim_s'],wall_s=meta['execution_wall_s'],model_calls=meta['model_calls'],
                         route_submissions=meta['path_submissions'],online_edits=meta['online_edits'],reference_hash=cfg['reference_sha256']))
    assert len({row['reference_hash'] for row in rows})==1
    table(root/'paired.csv',list(rows[0]),rows)
    for r in rows:print(r['controller'],r['success'],r['rmse_mm'],r['xy_mm'],r['shoulder_mm'],flush=True)

if __name__=='__main__':
    import argparse
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('src',type=Path)
    cli.add_argument('root',type=Path)
    cli.add_argument('--clearance-mm',type=float)
    cli.add_argument('--report-only',action='store_true')
    args=cli.parse_args()
    src,root=args.src,args.root
    if not args.report_only:
        root.mkdir(parents=True,exist_ok=False)
        with ProcessPoolExecutor(max_workers=2) as executor:
            jobs=[executor.submit(run,src,root,m,args.clearance_mm) for m in ('NDO','PD','CTC','FF')]
            for job in jobs:job.result()
    report(src,root)
