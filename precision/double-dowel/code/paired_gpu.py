"""Freeze only visual ROUTE references. Reset the PCIe or double pin scene per controller."""
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import sys,csv,json,filecmp,hashlib
import mujoco as mj
import numpy as np
from servo_tasks import card_model,fit,seated
from gpu_views import set_views
from paired_pin import commands,MODES
from servo_log import Trial,table
from fine_contact import Microsteps
from compare import controllers
from superservo.original.observer import NDO
import arm,reach,servo_metrics

def run(src,root,mode,grip_override=None,*,finger_guard=None,clearance=None):
    cfg=json.loads((src/'config.json').read_text())
    double=cfg.get('double_pin',False)
    ref=commands(src)
    assert np.isfinite(ref).all() and len(ref)>1
    updates={round(e['sim_s']*500):e for e in map(json.loads,(src/'events.jsonl').read_text().splitlines()) if e['event']=='submission'}
    source_grip=cfg.get('grip_profile','stock')
    grip=source_grip if grip_override is None else grip_override
    if double:
        from double_pin import model,score,SUBSTEPS
        from double_verify import audit
        assert grip_override is None and cfg['substeps']==SUBSTEPS
        gap=cfg['clearance_mm'] if clearance is None else clearance
        source_guard=cfg.get('finger_guard',False)
        guard=source_guard if finger_guard is None else finger_guard
        m=model(cfg['layout'],guard,gap)
        checks=audit(m,gap)
        grip_meta={k:cfg[k] for k in ('double_pin','clearance_mm','grip_profile','pad_mu','nominal_close_n_per_finger')}
        grip_meta.update(finger_guard=guard,source_finger_guard=source_guard,
                         source_clearance_mm=cfg['clearance_mm'],clearance_mm=gap)
        bodies=('Twin','TwinDie')
    else:
        assert clearance is None
        assert cfg['camera_rig']=='fixed_front_side_stereo_v1' and cfg['substeps']==8
        m,grip_meta=card_model(cfg['layout'],True,grip,with_grip_meta=True)
        grip_meta['card_variant']=cfg['card_variant']
        fit(m)
        set_views(m)
        bodies=('gpu','mainboard')
    d=mj.MjData(m)
    for j in range(2):
        d.qpos[9*j:9*j+9]=[0,-np.pi/4,0,-3*np.pi/4,0,np.pi/2,(-1)**j*np.pi/4,.04,.04]
        if j or mode in ('CTC','NDO'):
            sl=slice(8*j,8*j+7)
            m.actuator_gainprm[sl,0]=1
            m.actuator_biasprm[sl,:3]=0
            m.actuator_ctrllimited[sl]=False
    mj.mj_forward(m,d)
    folder=root/mode
    trial=Trial(folder,m,d,task=cfg['task'],controller=MODES[mode],layout=cfg['layout'],
        source_grip_profile=source_grip,**grip_meta,
        source=str(src),method='frozen Skydive reference replay',observation='fixed reference',speed=cfg['speed'],
        model_trace='complete',wrist_rgb=True,substeps=cfg['substeps'],defer_hd=True,
        external_load_n=0,reference_sha256=hashlib.sha256(ref.tobytes()).hexdigest())
    assert trial.config['initial_qpos_sha256']==cfg['initial_qpos_sha256']
    if double:(folder/'fixture.json').write_text(json.dumps(checks,indent=2))
    micro=Microsteps(m,folder,pair=bodies)
    ctrl='CTC' if mode=='NDO' else mode
    local=controllers(reach.scene())[ctrl]
    h=mj.MjData(local)
    base=m.body('Llink0').pos
    stream=arm.motion(local,h,None,mode=ctrl,references=((r[:3]-base,r[3:6],r[6:9],r[9]) for r in ref))
    obs=NDO(.002,d.qvel[:7]) if mode=='NDO' else None
    mass=np.empty((local.nv,local.nv))
    ok=False
    trial.run()
    try:
        for k,r in enumerate(ref):
            if k in updates:trial.log('reference_update',source_kind=updates[k]['kind'],points=updates[k]['points'])
            h.qpos[:]=d.qpos[:9];h.qvel[:]=d.qvel[:9]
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
            trial.before(r[:3],r[3:6],r[6:9],r[9])
            trial.after(micro.step(m,d))
            if obs:obs.update(mass[:7,:7],d.qvel[:7],tau_cmd-local.dof_damping[:7]*d.qvel[:7])
            mj.mj_forward(m,d)
        trial.stop()
        if double:
            detail=score(m,trial.frames,gap)
            (folder/'precision.json').write_text(json.dumps(detail,indent=2))
            ok=detail['success']
        else:
            ok=bool(seated(m,trial.frames))
    finally:
        micro.fp.close()
        trial.finish(ok)
    assert np.array_equal(commands(folder),ref)
    if mode=='NDO' and grip==source_grip and (not double or (source_guard==guard and gap==cfg['clearance_mm'])):
        assert np.array_equal(np.load(folder/'positions.npy'),np.load(src/'positions.npy'))
        assert filecmp.cmp(folder/'contact_substeps.csv',src/'contact_substeps.csv',shallow=False)
    print(mode,grip,ok,flush=True)

if __name__=='__main__':
    src,root=map(Path,sys.argv[1:3])
    root.mkdir(parents=True,exist_ok=False)
    with ProcessPoolExecutor(max_workers=2) as pool:
        jobs=[pool.submit(run,src,root,k) for k in ('NDO','PD','FF','CTC')]
        for job in jobs:job.result()
