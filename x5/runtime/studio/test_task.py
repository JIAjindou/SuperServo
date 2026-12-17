import unittest
from task import Task, home
import numpy as np

class TestDualX5(unittest.TestCase):
    def test_contact(self):
        t=Task()
        self.assertEqual((t.m.nu,t.m.neq,t.m.nmocap),(16,0,0))
        lifted=set()
        pinched=[]
        def observe(t):
            contacts=[{t.m.geom(g).name for g in c.geom} for c in t.d.contact]
            for i in range(4):
                if t.egg(i).xpos[2]>.09:
                    if all({f'Lpad{k}',f'shell{i}'} in contacts for k in (7,8)):
                        lifted.add(i)
            if all({f'Rpad{k}','knob'} in contacts for k in (7,8)):
                pinched.append(t.d.qpos[0])
        t.frame=observe
        t.demo()
        self.assertEqual(lifted,set(range(4)))
        self.assertGreater(np.ptp(pinched),1.5)
        self.assertEqual(t.score,100)
        t.d.ctrl[0]=.05
        t.run(150)
        self.assertEqual(t.score,90)

    def test_fault(self):
        t=Task()
        t.demo(True)
        self.assertEqual(t.score,100)
        t.reset()
        t.lid(0)
        with self.assertRaises(ValueError): t.transfer(0,0)

if __name__=='__main__': unittest.main()
