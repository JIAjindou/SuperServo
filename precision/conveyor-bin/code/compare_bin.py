"""Controller-only paired trials from an archived payload bin experiment."""
import sys,time,json
from pathlib import Path
import numpy as np
import mujoco as mj
import arm,reach,belt_task,bin_eval,servo_metrics,follow_audit
from compare import controllers
from fine_contact import Microsteps
from servo_log import Trial,table
sys.path.insert(0,str(Path('payload-route').resolve()))
from observer import NDO

def refs(folder):
    return np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=(*range(4,13),-1))

def replay(src,root,mode,factor=1,*,pulse_n=0):
    cfg=json.loads((src/'config.json').read_text())
    assert cfg['collection'] and cfg['substeps']==64
    cmds=refs(src)
    assert np.isfinite(cmds).all()
    changes={round(e['sim_s']*500):e for e in map(json.loads,(src/'events.jsonl').read_text().splitlines()) if e['event']=='submission'}
    if factor!=1:
        assert np.isfinite(factor) and factor>1
        # Keep the full final settling period. Only time-scale the approach and transfers.
        end=np.flatnonzero(np.diff(cmds[:,9]))[-1]+1
        assert cmds[end,9]==255 and not np.any(cmds[end:,3:9]) and not np.ptp(cmds[end:],axis=0).any()
        ticks=np.arange(0,end,factor)
        idx=ticks.astype(int)
        scaled=cmds[idx].copy()
        # Hermite interpolation between archived samples. Grip is zero-order held.
        mask=ticks!=idx
        if mask.any():
            h=.002
            t=(ticks[mask]-idx[mask])[:,None]
            p,v,a=np.split(cmds[idx[mask],:9],3,axis=1)
            endp,endv,enda=np.split(cmds[idx[mask]+1,:9],3,axis=1)
            b=v*h
            c=a*h*h/2
            r=endp-p-b-c
            u=endv*h-b-2*c
            w=enda*h*h-2*c
            d,e,f=10*r-4*u+w/2,-15*r+7*u-w,6*r-3*u+w/2
            scaled[mask,:3]=p+t*(b+t*(c+t*(d+t*(e+t*f))))
            scaled[mask,3:6]=(b+t*(2*c+t*(3*d+t*(4*e+t*5*f))))/h
            scaled[mask,6:9]=(2*c+t*(6*d+t*(12*e+t*20*f)))/h**2
        cmds=np.vstack((scaled,cmds[end:]))
        cmds[:,3:6]*=factor
        cmds[:,6:9]*=factor**2
        changes={int(np.ceil(k/factor)):e for k,e in changes.items()}
        cfg['belt_speed_m_s']*=factor
        cfg['speed']=f'simulation stress test x{factor}, fixed final settle, original actuator limits'
    if pulse_n:
        assert factor==1 and changes
        first=min(changes)
        on,off=first+400,first+700
        assert off+500<len(cmds)
    folder=root/mode
    m=belt_task.build(cfg['layout'],None,wrist=True,collection=True)
    d=mj.MjData(m)
    for i in range(2):
        d.qpos[i*9:i*9+9]=[0,-np.pi/4,0,-3*np.pi/4,0,np.pi/2,(-1)**i*np.pi/4,.04,.04]
        if i or mode in ('CTC','NDO'):
            s=slice(i*8,i*8+7)
            m.actuator_gainprm[s,0]=1
            m.actuator_biasprm[s,:3]=0
            m.actuator_ctrllimited[s]=False
    mj.mj_forward(m,d)
    d.ctrl[m.actuator('drive').id]=cfg['belt_speed_m_s']
    name={'FF':'PD + FF','NDO':'CTC + NDO'}.get(mode,mode)
    trial=Trial(folder,m,d,task='conveyor',controller=name,source=str(src),method='frozen Skydive references',
                wrist_pulse_n=pulse_n,model_trace='complete',observation='reference replay only',speed=cfg['speed'],layout=cfg['layout'],
                belt_speed_m_s=cfg['belt_speed_m_s'],collection=True,substeps=64,defer_hd=True)
    assert trial.config['initial_qpos_sha256']==cfg['initial_qpos_sha256']
    micro=Microsteps(m,folder,pair=('Twin','Bin'),second=('Hex','Bin'))
    control='CTC' if mode=='NDO' else mode
    local=controllers(reach.scene())[control]
    h=mj.MjData(local)
    base=m.body('Llink0').pos
    stream=arm.motion(local,h,None,references=((c[:3]-base,c[3:6],c[6:9],c[9]) for c in cmds),mode=control)
    obs=NDO(.002,d.qvel[:7]) if mode=='NDO' else None
    mass=np.empty((local.nv,local.nv))
    trial.run()
    success=False
    try:
        for k,c in enumerate(cmds):
            if pulse_n and k in (on,off):
                force=-pulse_n if k==on else 0.
                d.xfrc_applied[m.body('Lhand').id,2]=force
                trial.log('external_load',world_z_n=force)
            if k in changes:
                e=changes[k]
                trial.log('reference_update',source_kind=e['kind'],points=e['points'])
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
        frames=trial.frames+([d.qpos.copy()] if trial.samples%20 else [])
        success=bin_eval.score(m,frames,folder)
    finally:
        micro.fp.close()
        trial.finish(success)
    assert np.array_equal(cmds,refs(folder))
    score=json.loads((folder/'bin_score.json').read_text())
    x=np.loadtxt(folder/'trajectory.csv',delimiter=',',skiprows=1,usecols=(13,14,15))
    err=np.linalg.norm(x-cmds[:,:3],axis=1)*1000
    smooth=servo_metrics.calculate(folder,.005,.25)[0]
    follow_audit.evaluate(folder)
    return dict(controller=name,factor=factor,belt_mm_s=cfg['belt_speed_m_s']*1000,
                peak_reference_m_s=np.linalg.norm(cmds[:,3:6],axis=1).max(),sim_s=len(cmds)*.002,octagon=score['Twin']['in_bin'],hexagon=score['Hex']['in_bin'],
                rmse_mm=np.sqrt(np.mean(err**2)),peak_mm=err.max(),**smooth)

if __name__=='__main__':
    src=Path(sys.argv[1])
    factor=float(sys.argv[2]) if len(sys.argv)>2 else 1
    root=Path(sys.argv[3]) if len(sys.argv)>3 else Path('results/paired_bin')/str(time.time_ns())
    root.mkdir(parents=True)
    print(root,flush=True)
    rows=[]
    for mode in ('NDO','CTC','FF','PD'):
        rows.append(replay(src,root,mode,factor))
        print(rows[-1],flush=True)
        table(root/'paired.csv',list(rows[0]),rows)
