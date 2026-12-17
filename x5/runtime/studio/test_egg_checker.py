"""Boundary fixtures use mj_forward so imposed offsets are not integrated away."""
import unittest
from task import Task, slots, mj

class EggChecker(unittest.TestCase):
    def setUp(self):
        self.t = Task()
        self.d = self.t.d
        self.d.qvel[:] = 0
        for i,(x,y) in enumerate(slots):
            self.d.qpos[1+7*i:8+7*i] = [x,y,.02798,1,0,0,0]

    def check(self,n=40):
        mj.mj_forward(self.t.m,self.d)
        for _ in range(n):
            self.t.evaluate()
        return self.t.score

    def test_wall_and_lid(self):
        self.d.qpos[1] += .00903
        self.assertEqual(self.check(19),0)
        self.assertEqual(self.check(),90)
        self.d.qpos[0] = 0
        self.assertEqual(self.check(),100)
        self.d.qpos[-1] = .025
        self.assertEqual(self.check(),90)

    def test_outside(self):
        self.d.qpos[1] += .010
        self.assertEqual(self.check(),40)

    def test_moving_or_lifted(self):
        self.d.qvel[1] = .01
        self.assertEqual(self.check(),40)
        self.d.qpos[3] += .01
        self.d.qvel[1] = 0
        self.assertEqual(self.check(),40)

if __name__ == '__main__':
    unittest.main()
