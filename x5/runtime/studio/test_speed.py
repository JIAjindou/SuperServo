from tempfile import TemporaryDirectory
from pathlib import Path
from x5_session import Session
from control import MOTION_SPEED
import numpy as np

def check(root):
    assert MOTION_SPEED==3
    for mode in ['A','PD','FF','CTC','NDO']:
        s=Session('insert_tubes',mode,'ROUTE','check_MIXED_3',1,folder=root)
        assert s.limit==180 and s.b.m.opt.timestep==.002
        for i,l in enumerate(s.arms):
            s.command(i,'ready')
            while l.joint or s.jog:s.step()
            if mode=='A':
                s.command(i,'left',10,speed=3)
                assert len(s.jog[2][0])-1==round(160/3)
                while s.jog:s.step()
                s.command(i,'right',10,speed=1)
                assert len(s.jog[2][0])-1==160
                while s.jog:s.step()
                assert s.trace.extra['motion_speed_x']=='mixed'
                continue
            x=140 if i else -190
            route=f'{x} -270 130 1.5 stop\n{x+10} -270 120 1.2 close'
            try:s.command(i,'route',[route,0])
            except ValueError:pass
            else:raise AssertionError('Speed 0 accepted')
            s.command(i,'route',[route,3])
            assert l.count==250
            for _ in range(150):s.step()
            s.command(i,'route',[route,1])
            assert l.count-l.index==100 and l.plan[1].seconds==1.2
            assert s.trace.extra['motion_speed_x']=='mixed'
            s.command(i,'patch',[route.replace('120 1.2','115 1.2'),3])
            assert l.count-l.index==100
            for _ in range(100):s.step()
            assert l.count==200 and l.done==1
            for _ in range(200):s.step()
            assert l.dwelling and l.count==350
            for _ in range(350):s.step()
            assert l.curve is None and np.isfinite(s.b.d.qpos).all()
            s.command(i,'route',[route,1])
            assert l.count==750
            while l.curve:s.step()
        s.trace.raw.close();s.trace.events.close()
        if s.trace.ndo:s.trace.ndo.close()
        print(mode,'OK')
if __name__=='__main__':
    with TemporaryDirectory() as d:check(Path(d))
