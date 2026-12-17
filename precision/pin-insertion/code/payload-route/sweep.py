import csv
from pathlib import Path
import carry as c
import mujoco as mj
import numpy as np

def run(m,commands,wait,mode="PD",trace=None,frames=None):
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,0)
    mj.mj_forward(m,d)
    cube=d.body('cube').xpos
    wall=m.geom('wall').id
    hit=False
    errors=[]
    close=None
    contact_ms=contact_mm=None
    fingers={m.body(n).id for n in ('left_finger','right_finger')}
    block=m.body('cube').id
    previous=d.qpos[:7].copy()
    velocity=np.zeros(7)
    mass=np.empty((m.nv,m.nv))
    for phase,cmd,ref in commands:
        if phase==2 and wait==0:
            continue
        v=(cmd[:7]-previous)/.02
        acc=(v-velocity)/.02
        previous,velocity=cmd[:7],v
        if mode=="FF":
            m.actuator_biasprm[:7,0]=-m.actuator_biasprm[:7,2]*v
        d.ctrl[:]=cmd
        if phase==3 and close is None:
            start=d.time
            close=np.linalg.norm(d.site('tcp').xpos-ref)*1000
        for _ in range(round((wait/1000 if phase==2 else .02)/m.opt.timestep)):
            errors.append(np.linalg.norm(d.site('tcp').xpos-ref)*1000)
            if frames is not None:
                frames.append((d.qpos.copy(),phase,errors[-1]))
            if trace is not None:
                trace.writerow([mode,round(d.time,4),phase,errors[-1],*cube.copy()])
            if mode=="CTC":
                mj.mj_fullM(m,d,mass)
                a=acc+1600*(cmd[:7]-d.qpos[:7])+80*(v-d.qvel[:7])
                d.ctrl[:7]=mass[:7,:7]@a + m.dof_damping[:7]*d.qvel[:7]
            d.qfrc_applied[:7]=d.qfrc_bias[:7]
            mj.mj_step(m,d)
            hit |= wall in d.contact.geom
            mj.mj_fwdPosition(m,d)
            if phase==3 and contact_ms is None:
                pairs=m.geom_bodyid[d.contact.geom]
                touching={int(x+y-block) for x,y in pairs if x==block or y==block}
                if fingers <= touching:
                    contact_ms=round(1000*(d.time-start))
                    contact_mm=round(1000*np.linalg.norm(d.site('tcp').xpos-ref),3)
        if phase==4:
            lifted=cube[2]>.37
        if phase==5:
            crossed=cube[1]>.1 and cube[2]>.345
    final=np.linalg.norm(cube-[.49,.2,.205])*1000
    return [round(d.time,3),round(close,3),round(np.sqrt(np.mean(np.square(errors))),3),
            round(max(errors),3),int(lifted),int(crossed),int(hit),round(final,3),
            int(lifted and crossed and not hit and final<15),contact_ms,contact_mm]

def sweep():
    m=c.scene(c.setup)
    ref=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,ref,0)
    Path('results').mkdir(exist_ok=True)
    with open('results/sweep.csv','w',newline='') as f:
        w=csv.writer(f)
        w.writerow('speed,wait_ms,duration_s,close_mm,rmse_mm,peak_mm,lift,cross,wall,final_mm,success,contact_ms,contact_mm'.split(','))
        for speed in [.5,1,2,3,4]:
            phases=[]
            commands=[]
            for cmd,p in zip(c.plan(m,speed,phases),phases):
                if p==2 and commands[-1][0]==2:
                    continue
                ref.qpos[:7]=cmd[:7]
                mj.mj_forward(m,ref)
                commands.append((p,cmd,ref.site('tcp').xpos.copy()))
            for wait in [0,50,100,200,350]:
                row=[speed,wait,*run(m,commands,wait)]
                w.writerow(row)
                print(row,flush=True)
if __name__=='__main__':
    sweep()
