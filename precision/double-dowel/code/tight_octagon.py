"""Matched clearance sweep. Geometry audit independent of visual planner."""
from pathlib import Path
import csv,sys,time,subprocess
import numpy as np, mujoco as mj, shapely as sh
from pin_limits import rebuild


def outline(m,g):
    mesh=m.mesh(g.dataid[0]);a=mesh.vertadr[0]
    R=np.empty(9);mj.mju_quat2Mat(R,g.quat)
    v=(m.mesh_vert[a:a+mesh.vertnum[0]]@R.reshape(3,3).T+g.pos)*1000
    return sh.MultiPoint(v[:,:2]).convex_hull,np.ptp(v[:,2])

def audit(m,gap,name='Twin',faces=8):
    pin,length=outline(m,m.geom(name+'0'))
    walls=[outline(m,m.geom(j)) for j in range(m.ngeom) if m.geom(j).name.startswith(name+'wall')]
    gaps=np.array([pin.distance(w) for w,_ in walls])
    assert len(gaps)==faces and np.max(abs(gaps-gap))<.0001,gaps
    assert min(h for _,h in walls)>length
    return gaps

