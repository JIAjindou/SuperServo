"""Read-only diagnostics. Called after an attempt, never consulted by ROUTE."""
import json
import numpy as np
import mujoco as mj
from polygon_parts import profiles

def metrics(m,frames,items,clearance_mm=.05):
    d=mj.MjData(m)
    result={}
    for name,index in items:
        outline=profiles[index]*.65
        normals=np.roll(outline,-1,axis=0)-outline
        normals=normals[:,::-1]*[1,-1]
        normals/=np.linalg.norm(normals,axis=1)[:,None]
        limits=(outline*normals).sum(axis=1)+clearance_mm
        verts=np.array([[x,y,z] for z in (0,-26) for x,y in outline])
        errors=[]
        for q in frames[-13:]:
            d.qpos[:]=q
            mj.mj_forward(m,d)
            b=d.body(name)
            p=(b.xpos-d.body(name+'Die').xpos)*1000
            corners=verts@b.xmat.reshape(3,3).T+p
            errors.append([np.linalg.norm(p[:2]),np.max(abs(corners[:len(outline),2]-100)),
                           np.max(corners[:,:2]@normals.T-limits),sum(q[7:9])*1000])
        values=np.array(errors)
        xy,z,excess=values[:,:3].max(axis=0)
        grip=values[:,3].min()
        ok=len(values)==13 and xy<=clearance_mm and z<=clearance_mm and excess<=.00001 and grip>=75
        result[name]=dict(xy_mm=xy,shoulder_mm=z,wall_excess_mm=excess,min_open_mm=grip,success=bool(ok))
    return result

def evaluate(g,items):
    gap=g.trial.config.get('clearance_mm',.05)
    results=metrics(g.m,g.frames,items,gap)
    if gap!=.05:
        strict=metrics(g.m,g.frames,items,.05)
        (g.folder/'strict_005.json').write_text(json.dumps(strict,indent=2))
    (g.folder/'precision.json').write_text(json.dumps(results,indent=2))
    return all(item['success'] for item in results.values())
