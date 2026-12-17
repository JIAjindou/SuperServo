"""Chen et al. (2000), eqs. 9-13, velocity-only auxiliary state for 7 joints."""
import numpy as np


class NDO:
    def __init__(self,dt,velocity,gain=40.):
        self.dt=dt
        self.b=gain
        self.z=-gain*velocity.copy()
        self.estimate=np.zeros(7)

    def update(self,M,velocity,applied_minus_bias):
        # p=b*v, L=b*M^-1. Backward Euler in z, frozen M over one step.
        # (I+hL) dhat_next = z + p_next - hL*(tau-G).
        h=self.dt*self.b
        rhs=M@(self.z+self.b*velocity)-h*applied_minus_bias
        self.estimate=np.linalg.solve(M+h*np.eye(7),rhs)
        self.z=self.estimate-self.b*velocity
