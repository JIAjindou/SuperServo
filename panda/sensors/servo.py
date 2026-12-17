"""Nominal robot-only controller. No plant object or scene arguments."""
import numpy as np
import mujoco as mj
import reach
from observer import NDO
from functools import lru_cache

@lru_cache(None)
def nominal():
    m=reach.scene()
    assert m.nq==m.nv==9 and m.nbody>7
    return m

def enc(d):
    # Adapter reads only seven joints and the two jaw encoders.
    return np.round(d.qpos[:9],6),np.round(d.qvel[:9],4)

def tcp(q):
    m=nominal()
    data=mj.MjData(m)
    data.qpos[:]=q
    mj.mj_fwdPosition(m,data)
    return data.site('tcp').xpos.copy()

class Servo:
    def __init__(self,position,velocity):
        self.m=m=nominal()
        self.ik=mj.MjData(m)
        self.ik.qpos[:]=position
        mj.mj_forward(m,self.ik)
        self.R=self.ik.site('tcp').xmat.reshape(3,3).copy()
        self.obs=NDO(.002,velocity[:7])
        self.model=mj.MjData(m)
        self.H=np.empty((9,9))
        self.j=np.zeros((6,9));self.dj=self.j.copy()
        self.limits=m.actuator_forcerange[:7].copy()
    def command(self,pos,vel,p,v,a):
        m,ik,R,jac,dj=self.m,self.ik,self.R,self.j,self.dj
        J=jac[:,:7]
        site=ik.site('tcp')
        for _ in range(3):
            mj.mj_forward(m,ik)
            mj.mj_jacSite(m,ik,jac[:3],jac[3:],site.id)
            rot=.5*np.cross(site.xmat.reshape(3,3).T,R.T).sum(axis=0)
            if np.linalg.norm(p-site.xpos)<1e-7 and np.linalg.norm(rot)<1e-7:
                break
            ik.qpos[:7]+=np.linalg.pinv(J)@np.r_[p-site.xpos,rot]
        mj.mj_forward(m,ik)
        q=ik.qpos[:7]
        if np.linalg.norm(site.xpos-p)>1e-4 or np.any(q<m.jnt_range[:7,0]) or np.any(q>m.jnt_range[:7,1]):
            raise ValueError(f'IK infeasible near {p}')
        mj.mj_jacSite(m,ik,jac[:3],jac[3:],site.id)
        inv=np.linalg.pinv(J)
        dq=inv@np.r_[v,0,0,0]
        ik.qvel[:7]=dq
        mj.mj_forward(m,ik)
        mj.mj_jacDot(m,ik,dj[:3],dj[3:],site.xpos,m.body('hand').id)
        ddq=inv@(np.r_[a,0,0,0]-dj[:,:7]@dq)
        b=self.model
        b.qpos[:]=pos
        b.qvel[:]=vel
        mj.mj_forward(m,b)
        mj.mj_fullM(m,b,self.H)
        self.bias=b.qfrc_bias[:7].copy()
        tau=self.H[:7,:7]@(ddq+1600*(q-pos[:7])+80*(dq-vel[:7]))+m.dof_damping[:7]*vel[:7]+self.bias-self.obs.estimate
        self.predicted=np.clip(tau,*self.limits.T)
        if not np.isfinite(tau).all():raise ValueError('Invalid control request')
        return tau
    def observe(self,velocity):
        net=self.predicted-self.bias-self.m.dof_damping[:7]*velocity[:7]
        self.obs.update(self.H[:7,:7],velocity[:7],net)
