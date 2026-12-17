"""Physical state never enters the UI except via cameras and robot telemetry."""
from pathlib import Path
import sys,time
import numpy as np
import mujoco as mj
from sky_gpu import GPU,window
from fine_contact import configure,Microsteps
from studio_live import Studio

def model(i,single=True,wrist=False,clearance_mm=.05):
    from tight_octagon import audit,rebuild
    m=configure(rebuild(i,clearance_mm,single=single,wrist=wrist),64)
    audit(m,clearance_mm)
    return m

class Insert(GPU):
    def __init__(self,i,out,replay=False,wrist=False,clearance_mm=.05):
        super().__init__(i,model_factory=lambda k:model(k,not replay,wrist,clearance_mm),wrist_rgb=wrist,output=out,task='metal insert',single_part=not replay,
                         model="NA" if replay else "Skydive desktop",substeps=64,clearance_mm=clearance_mm,
                         method="frozen validation" if replay else "ROUTE interactive",motion_limit_s=14,defer_hd=True,preview=True)
        self.micro=Microsteps(self.m,self.folder)
    def finish(self,result='NA'):
        self.micro.fp.close()
        # Score retrospectively. No automatic commands or messages back to the UI.
        if self.started:
            result=not self.failed and self.curve is None and len(self.frames)>=12
            d=mj.MjData(self.m)
            for q in self.frames[-12:]:
                d.qpos[:]=q
                mj.mj_forward(self.m,d)
                b=d.body('Twin')
                x,y,z=(b.xpos-d.body('TwinDie').xpos)*1000
                result=bool(result and np.hypot(x,y)<3 and abs(z-100)<1 and b.xmat[8]>np.cos(np.deg2rad(3)))
        if self.trial.config['single_part']:
            from precision_fit import evaluate
            ok=evaluate(self,[('Twin',1)])
            result=bool(self.started and result and ok)
        return super().finish(result)

if __name__=='__main__':
    layout=int(sys.argv[1])
    g=Insert(layout,Path('results/sky_insert')/str(layout)/'trials')
    studio=Studio(g.m,preview=True)
    g._studio=studio
    window(g,studio,'PANDA / INSERT')
