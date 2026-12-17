from live import Live,Curve
from cameras import scene
from compare import controllers
import numpy as np
import json

def check():
    for name,m in controllers(scene()).items():
        l=Live(m,name)
        l.target(np.array([.49,-.2,.39]),1)
        for _ in range(210):l.step()
        before=l.reference()
        l.target(np.array([.48,-.15,.36]),.8)
        assert all(np.allclose(a,b) for a,b in zip(before,l.reference()))
        assert np.linalg.norm(before[1])>.01 and l.edits==1
        for _ in range(450):l.step()
        assert not l.error and l.curve is None
        l.reset()
        l.demo=json.load(open('waypoints.json'))
        l.advance_demo()
        for _ in range(4000):l.step()
        err=1000*np.linalg.norm(l.d.body('cube').xpos-[.49,.2,.205])
        print(name,l.edits,l.error,err)
        assert not l.error and l.edits==3
        if name=='CTC':assert err<1
if __name__=='__main__':check()
