"""Three ROUTE tasks. All fit probes run on isolated MjData, never on an executing scene."""
from pathlib import Path
import sys,json
import mujoco as mj
import numpy as np
import pc_contact,belt_task
from fine_contact import Microsteps
from sky_gpu import GPU,window
from sky_insert import Insert
from studio_live import Studio

def card_model(seed,wrist=False):
    m=pc_contact.scene(lambda xml,w:pc_contact.exact(xml,w,matched=True,seed=seed,wrist=wrist))
    m.opt.timestep=.00025
    m.actuator_gainprm[7,0]=60/255
    m.actuator_biasprm[7,:3]=[-30,0,-250]
    return m

def fit(m):
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    board=d.body('mainboard')
    center=board.xpos+board.xmat.reshape(3,3)@np.array([.06734,.185395,.01346])
    origin=center-d.body('gpu').xmat.reshape(3,3)@np.array([.05715,.11115,.0040896])
    ids={board.id,d.body('gpu').id}
    def probe(depth,dy=0):
        d.qpos[18:21]=origin+np.array([0,dy,-depth])*.001
        mj.mj_forward(m,d)
        return max([0.]+[-1000*c.dist for c in d.contact if set(m.geom_bodyid[c.geom])==ids])
    sweep=max(probe(z) for z in np.linspace(0,9,181))
    lateral=min(probe(4,s) for s in (-.25,.25))
    stop=probe(9.5)
    if sweep>1e-5 or lateral<=0 or stop<=0:raise ValueError((sweep,lateral,stop))
    return dict(max_overlap_to_9mm=sweep,offset_overlap_mm=lateral,stop_overlap_mm=stop)

def seated(m,frames):
    d=mj.MjData(m)
    if len(frames)<12:return False
    for q in frames[-12:]:
        d.qpos[:]=q
        mj.mj_forward(m,d)
        card,board=d.body('gpu'),d.body('mainboard')
        edge=np.array([[x,111.15,4.0896] for x in [45.2,129.1]])
        pos=(card.xpos-board.xpos)*1000+edge@card.xmat.reshape(3,3).T
        local=pos@board.xmat.reshape(3,3)
        depths=13.46-local[:,2]
        if not (np.all((depths>=8.8)&(depths<=9.25)) and np.all(abs(local[:,0]-67.34)<.16)
                and np.all(abs(local[:,1]-(185.395+57.15-edge[:,0]))<.16) and sum(q[7:9])>.075):
            return False
    return True

class Card(GPU):
    auto_score=True
    def __init__(self,i,out,wrist=False):
        m=card_model(i,wrist)
        audit=fit(m)
        super().__init__(i,model_factory=lambda _:m,output=out,substeps=8,fixture_audit='pass',
                         card_variant='matched_v1',wrist_rgb=wrist,model='Skydive desktop' if wrist else 'NA',defer_hd=True,preview=True,motion_limit_s=14)
        (self.folder/'fixture.json').write_text(json.dumps(audit))
        self.micro=Microsteps(m,self.folder,pair=('gpu','mainboard'))
    def finish(self,result='NA'):
        self.micro.fp.close()
        return super().finish(bool(self.started and not self.failed and self.curve is None and seated(self.m,self.frames)))

class Conveyor(GPU):
    timed_out=False
    @property
    def running_belt(self):
        return self.started and not self.timed_out
    def __init__(self,i,out,clearance_mm=belt_task.CLEARANCE_MM,**metadata):
        self.collection=metadata.get("collection",False)
        speed=metadata.pop('drive_speed',belt_task.SPEED)
        super().__init__(i,**metadata,model_factory=lambda k:belt_task.build(k,clearance_mm,wrist=metadata.get("wrist_rgb",False),collection=self.collection),output=out,task='conveyor',moving_close=True,belt_speed_m_s=speed,
                         horizon_s=belt_task.HORIZON,release_interval_s=belt_task.INTERVAL*belt_task.SPEED/speed,substeps=64,clearance_mm=clearance_mm,preview=True,defer_hd=True,motion_limit_s=14)
        self.micro=Microsteps(self.m,self.folder,pair=('Twin','Bin'),second=('Hex','Bin')) if self.collection else Microsteps(self.m,self.folder,second=('Hex','HexDie'))
        self.d.ctrl[self.m.actuator('drive').id]=speed
    def submit(self,points):
        if self.timed_out:raise ValueError('Time limit')
        if points[-1].action=='flyclose':
            self.log('rejected',reason='Missing follow-through')
            raise ValueError('flyclose requires a following waypoint')
        super().submit(points)
    def step(self):
        if self.timed_out:return
        super().step()
        if self.d.time>=belt_task.HORIZON-1e-8:
            self.timed_out=True
            self.curve=None
            self.trial.stop()
            self.log('time_limit')
    def finish(self,result='NA'):
        from precision_fit import evaluate
        self.micro.fp.close()
        if self.collection:
            from bin_eval import score
            ok=score(self.m,self.frames,self.folder)
        else:ok=evaluate(self,[('Hex',0),('Twin',1)])
        return super().finish(bool(self.started and not self.failed and ok))

TASKS={'gpu':Card,'octagon':Insert,'belt':Conveyor}
if __name__=='__main__':
    task=sys.argv[1]
    if task=='handoff':
        from belt_handoff import Handoff
        TASKS[task]=Handoff
    seed=int(sys.argv[2]) if len(sys.argv)>2 else 6
    g=TASKS[task](seed,Path('results/servo_tasks')/task/str(seed)/'trials')
    g._studio=Studio(g.m,preview=True)
    window(g,g._studio,'PANDA / '+task.upper())
