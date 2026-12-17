"""Plant wrapper. Sensors -> controller -> actuator. Evaluation has no feedback path."""
import mujoco as mj
from servo import Servo,enc

def motion(m,d,points,record=False,references=None,mode='NDO',scenario=None):
    assert mode=='NDO' and references is not None and m.opt.timestep==.002
    servo=Servo(*enc(d))
    for p,v,a,grip in references:
        d.ctrl[:7]=servo.command(*enc(d),p,v,a)
        d.ctrl[7]=grip
        scenario.apply(m,d)
        mj.mj_step(m,d)
        servo.observe(enc(d)[1])
        scenario.estimate=servo.obs.estimate.copy()
        mj.mj_forward(m,d)
        yield p,bool(m.geom('wall').id in d.contact.geom)
