"""Separate plant-side load injection to verify NDO sign and convergence."""
import numpy as np
import mujoco as mj
from cameras import models_for
from scenarios import Scenario
from spatial import motion


class TorqueStep(Scenario):
    def apply(self,m,d):
        if .2<=d.time<1.4:
            d.qfrc_applied[:7]+=load


if __name__=='__main__':
    load=np.array([1.,-.8,.3,.9,-.5,.1,-.1])
    m=models_for('carry')['NDO']
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,0)
    mj.mj_forward(m,d)
    test=TorqueStep('carry')
    hold=dict(xyz=d.site('tcp').xpos.copy(),seconds=2.6,grip='open')
    for i,_ in enumerate(motion(m,d,[hold],mode='NDO',scenario=test)):
        if i in (90,680,1280):
            err=np.max(abs(test.estimate-(load if i==680 else 0)))
            print('t',round(d.time,3),'max error Nm',err)
            assert err<.01
