"""Offline only. Test both collision meshes in bin coordinates after release."""
import json
import numpy as np
import mujoco as mj

def score(m,frames,folder):
    d=mj.MjData(m)
    result={}
    for name in ('Twin','Hex'):
        good=len(frames)>=13
        centres=[]
        supported_frames=0
        floor=m.geom('bin_floor').id
        part={m.geom(name+s).id for s in ('Cap','0')}
        for q in frames[-13:]:
            d.qpos[:]=q
            mj.mj_forward(m,d)
            centres.append(d.body(name).xpos.copy()*1000)
            verts=[]
            for suffix in ('Cap','0'):
                g=m.geom(name+suffix)
                mesh=m.mesh(g.dataid[0])
                a=mesh.vertadr[0]
                v=m.mesh_vert[a:a+mesh.vertnum[0]]
                verts.append((v@d.geom_xmat[g.id].reshape(3,3).T+d.geom_xpos[g.id]-d.body('Bin').xpos)*1000)
            xyz=np.vstack(verts)
            # Soft contact allows resting meshes to sink slightly into the floor.
            supported=any(floor in c.geom and part.intersection(c.geom) and
                          abs(c.frame[2])>.9 and c.dist<=0 for c in d.contact)
            supported_frames+=int(supported)
            inside=(np.abs(xyz[:,:2])<=[100.05,160.05]).all() and supported and xyz[:,2].min()>0 and xyz[:,2].max()<=96.05
            good=good and inside and sum(q[7:9])>.075
        result[name]=dict(floor_contact_frames=supported_frames,in_bin=bool(good),end_mm=centres[-1].tolist())
    (folder/'bin_score.json').write_text(json.dumps(result,indent=2))
    return all(x['in_bin'] for x in result.values())
