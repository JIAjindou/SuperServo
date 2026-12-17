"""Colliders derived in native GLB coordinates. Only offline diagnostics inspect contact pairs."""
from gpu import *
import shapely as sh
root=out/'precise'
root.mkdir(parents=True,exist_ok=True)
def patches(T,z):
    tri=T[np.all(np.abs(T[:,:,2]-z)<.0002,axis=1),:,:2]
    return sh.union_all(sh.polygons(tri),grid_size=.00001)
def split(poly):
    # Merge adjacent triangles only when their union is convex, never bridge a void.
    polys=list(sh.get_parts(sh.constrained_delaunay_triangles(poly)))
    for k in range(12):
        remaining=[]
        tree=sh.STRtree(polys)
        used=set()
        for j,p in enumerate(polys):
            if j in used:continue
            for i in tree.query(p):
                if i<=j or i in used:continue
                h=p.union(polys[i])
                if h.geom_type=='Polygon' and h.convex_hull.area-h.area<1e-8:
                    used.add(i);p=h;break
            remaining.append(p)
        polys=remaining
        if not used:break
    assert abs(poly.area-sum(g.area for g in polys))<.001
    return polys
def exact(xml,w,matched=False,seed=None,wrist=False):
    initial=make(xml,w,seed)
    if wrist:
        from world import wrist_rgb
        add(w,'camera',name='front',pos='1.23 -.43 .72',xyaxes='.4 .81 0 -.58 .29 .81',fovy='36')
        add(w,'camera',name='side',pos='.46 -1.08 .39',xyaxes='1 0 0 0 .25 1',fovy='32')
        wrist_rgb(w)
    card=w.find("body[@name='gpu']")
    board=w.find("body[@name='mainboard']")
    b=initial.body('gpu')
    add(card,'inertial',pos=vec(b.ipos),quat=vec(b.iquat),mass=str(b.mass[0]),diaginertia=vec(b.inertia))
    for node in (card,board):
        for g in list(node.findall('geom')):
            if g.get('name').startswith(('tab','back','boardcore','housing','floor','stop','latch','rail')):node.remove(g)
    if matched:
        io=card.find("geom[@name='io']")
        io.set('pos',metric([-.43,54.075,29.535]))
        io.set('size',metric([.43,58.075,29.535]))
    a=xml.find('asset')
    data=np.load(assets/'surfaces.npz')
    def extrude(node,label,profile,z0,z1):
        for j,poly in enumerate(split(profile)):
            n=label+str(j)
            coords=np.asarray(poly.convex_hull.exterior.coords)[:-1]
            vertices=np.vstack([np.c_[coords,np.full(len(coords),z)] for z in (z0,z1)])
            add(a,'mesh',name=n,vertex=metric(vertices.flatten()),inertia='shell')
            add(node,'geom',name=n,type='mesh',mesh=n,mass='0',group='3',rgba='0 0 0 0')
    def layer(node,label,key,z,z0,z1):
        tri=data[key]
        if matched and label=='laminate':
            from pcb_variant import profile
            tri=profile(tri)
            label='matchedPCB'
        extrude(node,label,patches(tri,z),z0,z1)
    layer(card,'laminate','gPrinted circuit board',3.3046,3.3046,4.8746)
    layer(card,'backplate','gBackplate',.7046,.7046,2.3046)
    layer(card,'shroud','gShroud',54.8746,52.0746,54.8746)
    # Separate thin contacts: one box per rectangular plated pad.
    for side,z in enumerate([3.2846,4.8946]):
        pads=sh.get_parts(patches(data['gGold-finger contacts (x16)'],z))
        assert len(pads)==82
        for j,p in enumerate(pads):
            l,h,r,t=p.bounds
            assert abs(p.area-(r-l)*(t-h))<.0001
            add(card,'geom',name=f'pad{side}_{j}',type='box',pos=metric([(l+r)/2,(h+t)/2,z+(.01 if side==0 else -.01)]),size=metric([(r-l)/2,(t-h)/2,.01]),group='3',rgba='0 0 0 0',mass='0')
    key='bPCIe x16 slot 4'
    layer(board,'socket',key,13.46,2.21,13.46)
    layer(board,'floor',key,3.71,2.21,3.71)
    layer(board,'latch',key,11.21,2.21,11.21)
    # Physical fan hubs and blade outermost surfaces within the openings.
    for i in [1,2,3]:
        for part in ['hub','blades']:
            name=f'Fan {i} {part}'
            T=data['g'+name]
            v=np.unique(T.reshape(-1,3),axis=0)
            # Rotating envelope, not filled to the front panel.
            lo,hi=v.min(0),v.max(0)
            add(card,'geom',name=name,type='cylinder',pos=metric((lo+hi)/2),size=metric([(hi[0]-lo[0])/2,(hi[2]-lo[2])/2]),group='3',rgba='0 0 0 0',mass='0')
    for g in board.findall('geom')+card.findall('geom'):
        if g.get('name').startswith(('socket','floor','latch','pad','laminate','matchedPCB')):
            g.attrib.update(priority='1',solref='.004 1',solimp='.99 .999 .0001')
    xml.find('option').attrib.update(iterations='100',tolerance='1e-10',ccd_tolerance='1e-9')
    return mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
def load(i):
    m=mj.MjModel.from_binary_path(str(root/f'{i}.mjb'))
    m.actuator_gainprm[7,0]=60/255
    m.actuator_biasprm[7,:3]=[-30,0,-250]
    return m
def check(m):
    d=mj.MjData(m)
    mj.mj_forward(m,d)
    b=d.body('mainboard')
    aim=b.xpos+ b.xmat.reshape(3,3)@np.array([.06734,.185395,.01346])
    shift=aim-d.body('gpu').xmat.reshape(3,3)@np.array([.05715,.11115,.0040896])
    def probe(x,y,depth):
        d.qpos[18:21]=shift+np.array([x,y,-depth])*.001
        mj.mj_forward(m,d)
        pairs=[]
        for c in d.contact:
            names=[m.geom(j).name for j in c.geom]
            if set(m.geom_bodyid[c.geom])=={m.body('mainboard').id,m.body('gpu').id} and c.dist<0:
                pairs.append((round(c.dist*1000,5),*names))
        return sorted(pairs)
    for case in [(0,0,-.1),(0,0,1),(0,.25,1),(1,0,1),(0,0,3),(0,0,4),(0,0,6)]:
        print(case,probe(*case)[:3])
if __name__=='__main__':
    for i in (1,2,3):
        m=scene(exact)
        mj.mj_saveModel(m,str(root/f'{i}.mjb'),None)
        print(m.ngeom,m.body('gpu').mass)
        check(m)
