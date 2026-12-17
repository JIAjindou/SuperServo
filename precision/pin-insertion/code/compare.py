import csv
import copy
from pathlib import Path
import numpy as np
import mujoco as mj
import carry
from sweep import run

def controllers(m):
    models={'PD':m,'FF':copy.copy(m),'CTC':copy.copy(m)}
    torque=models['CTC']
    torque.actuator_gainprm[:7,0]=1
    torque.actuator_biasprm[:7,:3]=0
    torque.actuator_ctrllimited[:7]=False
    assert torque.actuator_forcelimited[:7].all()
    return models

def compare():
    out=Path('results')
    out.mkdir(exist_ok=True)
    m=carry.scene(carry.setup)
    ref=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,ref,0)
    models=controllers(m)
    with (out/'compare.csv').open('w',newline='') as f,(out/'focus.csv').open('w',newline='') as g:
        w,t=csv.writer(f),csv.writer(g)
        w.writerow('mode speed wait_ms duration_s close_mm rmse_mm peak_mm lift cross wall final_mm success contact_ms contact_mm'.split())
        t.writerow('mode time_s phase error_mm cube_x_m cube_y_m cube_z_m'.split())
        for speed in [.5,1,2,3,4]:
            phases=[]
            cmds=[]
            for cmd,p in zip(carry.plan(m,speed,phases),phases):
                if p==2 and cmds[-1][0]==2:
                    continue
                ref.qpos[:7]=cmd[:7]
                mj.mj_forward(m,ref)
                cmds.append((p,cmd,ref.site('tcp').xpos.copy()))
            for mode,model in models.items():
                for wait in [0,50,100,200,350]:
                    row=run(model,cmds,wait,mode,t if speed==4 and wait==0 else None)
                    w.writerow([mode,speed,wait,*row])
                f.flush()

if __name__=='__main__':
    compare()
