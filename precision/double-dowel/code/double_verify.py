"""Isolated checks for the dual dowel fixture, never a motion planner."""
from pathlib import Path
import numpy as np, mujoco as mj, json
from double_pin import model,score,GAP,SIDES
from shapely.geometry import MultiPoint,Point
from shapely.ops import unary_union

def audit(m,gap=GAP):
    d=mj.MjData(m)
    assert m.nq==25 and m.jnt_type[-1]==mj.mjtJoint.mjJNT_FREE
    mj.mj_forward(m,d)
    ids={m.body(x).id for x in ('Twin','TwinDie')}
    wall_gaps=[]
    for k,x in enumerate((-48.,48.)):
        g=m.geom(f'dowel{k}')
        assert g.type[0]==mj.mjtGeom.mjGEOM_CYLINDER and g.contype[0]!=0 and g.group[0]==0
        np.testing.assert_allclose(1000*g.pos,[x,0,-8])
        np.testing.assert_allclose(1000*g.size[:2],[8,8])
        polys=[]
        for i in range(SIDES):
            w=m.geom(f'bore{k}_{i}')
            assert w.group[0]==0 and w.contype[0]!=0
            mesh=m.mesh(w.dataid[0]);R=np.empty(9);mj.mju_quat2Mat(R,w.quat)
            v=(m.mesh_vert[mesh.vertadr[0]:mesh.vertadr[0]+mesh.vertnum[0]]@R.reshape(3,3).T+w.pos)*1000
            np.testing.assert_allclose([v[:,2].min(),v[:,2].max()],[62,86],atol=.00001)
            poly=MultiPoint(v[:,:2]).convex_hull
            polys.append(poly);wall_gaps.append(Point(x,0).distance(poly)-8)
        assert abs(unary_union(polys).area-(32**2-SIDES*(8+gap)**2*np.tan(np.pi/SIDES)))<.001
    assert max(abs(np.array(wall_gaps)-gap))<.00001
    assert m.geom('plate').contype[0] and m.geom('plate').group[0]==0
    origin=d.body('TwinDie').xpos.copy()
    def probe(depth,x=0,y=0,yaw=0):
        d.qpos[18:21]=origin+np.array([x,y,102-depth])*.001
        d.qpos[21:25]=[np.cos(yaw/2),0,0,np.sin(yaw/2)]
        mj.mj_forward(m,d)
        return max([0.]+[-c.dist*1000 for c in d.contact if set(m.geom_bodyid[c.geom])==ids])
    sweep=max(probe(t) for t in np.linspace(0,16,81))
    def radial(offset):
        return [probe(8,offset*np.cos(a),offset*np.sin(a)) for a in np.arange(16)*np.pi/8]
    ok=max(radial(gap-.01))
    blocked=min(radial(gap+.01))
    tilt=probe(8,yaw=np.deg2rad(1))
    stop=probe(16.1)
    assert sweep<1e-5 and ok<1e-5 and blocked>.003 and tilt>.1 and stop>.09,(sweep,ok,blocked,tilt,stop)
    probe(16);d.qpos[7:9]=.04
    assert score(m,[d.qpos]*13,gap)['success']
    d.qpos[7:9]=.02
    assert not score(m,[d.qpos]*13,gap)['success']
    d.qpos[7:9]=.04;probe(15)
    assert not score(m,[d.qpos]*13,gap)['success']
    probe(16,x=gap+.01)
    assert not score(m,[d.qpos]*13,gap)['success']
    d=mj.MjData(m)
    for i in range(2):d.qpos[i*9:i*9+9]=[0,-np.pi/4,0,-3*np.pi/4,0,np.pi/2,(-1)**i*np.pi/4,.04,.04]
    mj.mj_forward(m,d)
    assert min([c.dist for c in d.contact]+[0.])>=-1e-7
    return dict(min_gap_mm=min(wall_gaps),max_facet_gap_mm=max(wall_gaps),max_radial_gap_mm=(8+gap)/np.cos(np.pi/SIDES)-8,
           aligned_max_overlap_mm=sweep,inner_offset_mm=gap-.01,inner_overlap_mm=ok,
           outer_offset_mm=gap+.01,outer_overlap_mm=blocked,
           rotation_one_deg_overlap_mm=tilt,overtravel_overlap_mm=stop,solid_mass_kg=m.body('Twin').mass[0])
if __name__=='__main__':
    from studio_live import Studio
    from PIL import Image
    m=model(6)
    folder=Path('results/paired_double/check');folder.mkdir(exist_ok=True,parents=True)
    d=mj.MjData(m)
    for i in range(2):d.qpos[i*9:i*9+9]=[0,-np.pi/4,0,-3*np.pi/4,0,np.pi/2,(-1)**i*np.pi/4,.04,.04]
    mj.mj_forward(m,d)
    studio=Studio(m,preview=True,hd=True);studio.payload=True
    views=list(studio.render(d))
    for im,name in zip(views,('front','top','side','wrist')):im.save(folder/(name+'.png'))
    np.save(folder/'depth.npy',studio.depth_mm)
    print(audit(m))
