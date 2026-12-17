"""Reproduce the pen-holder JOG sequence including idle time and arm changes."""
from pathlib import Path
from tempfile import TemporaryDirectory
from x5_session import Session
import numpy as np

def run(root):
    s=Session('fill_pen_holder','A','JOG','hold',1,folder=root)
    def send(i,cmd,step=10):
        s.command(i,cmd,step)
        while s.jog:s.step()
    send(1,'ready')
    send(1,'left',50)
    send(1,'down',50)
    send(1,'down',20)
    send(1,'close')
    def check():
        for _ in range(500):
            s.step()
            assert s.trace.masks[1]&16 and s.arms[1].closed
            assert np.allclose(s.b.d.ctrl[-2:],.003)
    check()
    send(0,'ready')
    check()
    send(0,'left',20)
    send(0,'close')
    check()
    send(0,'open')
    send(0,'home')
    check()
    send(1,'open')
    for _ in range(250):s.step()
    assert not s.trace.masks[1] and not s.arms[1].closed
    s.trace.raw.close()
    s.trace.events.close()
    print('JOG retained right handle contact through idle and left actions, then released.')
if __name__=='__main__':
    with TemporaryDirectory() as d:run(Path(d))
