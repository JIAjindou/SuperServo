"""Parallel dowel insertion. All dimensions in mm. No targets returned to the operator."""
from pathlib import Path
import json
import numpy as np
import mujoco as mj
from world import add,vec,scene,wrist_rgb
from metal import metric,scene as metal_scene
from servo_tasks import card_grip
from fine_contact import configure,Microsteps
from sky_gpu import GPU

PITCH=96.
RAD=8.
GAP=.1
SEAT_TOL=.5  # Independent axial seating tolerance, unchanged from the 0.5 mm test.
SHANK=16.
THICK=24.
LIP=86.
SIDES=96
SUBSTEPS=16
ENDS=(-PITCH/2,PITCH/2)
BOTTOM=58.
ENGINEERING=dict(solref='.0015 1',solimp='.99 .999 .00005')
VIS=dict(contype='0',conaffinity='0',mass='0')

def outline(x,y,c):
    return np.array([[-x+c,-y],[x-c,-y],[x,-y+c],[x,y-c],[x-c,y],[-x+c,y],[-x,y-c],[-x,-y+c]],float)

def assembly(xml,w,seed,gap=GAP):
    rng=np.random.default_rng(seed)
    p=rng.uniform([368,-143],[405,-117])
    h=rng.uniform([438,89],[471,119])
    asset=xml.find('asset')
    def prism(b,name,xy,z0,z1,mat,**kw):
        vertices=np.array([[x,y,z] for z in (z0,z1) for x,y in xy])
        add(asset,'mesh',name=name,vertex=metric(vertices.ravel()))
        return add(b,'geom',type='mesh',mesh=name,name=name,material=mat,**kw)
    def box(b,name,pos,dims,mat,**kw):
        return add(b,'geom',name=name,type='box',pos=metric(pos),size=metric(np.array(dims)/2),material=mat,**kw)
    def cyl(b,name,pos,r,length,mat,**kw):
        return add(b,'geom',name=name,type='cylinder',pos=metric(pos),size=metric([r,length/2]),material=mat,**kw)
    cradle=add(w,'body',name='Cradle',pos=metric([*p,0]))
    die=add(w,'body',name='TwinDie',pos=metric([*h,0]))
    part=add(w,'body',name='Twin',pos=metric([*p,BOTTOM+SHANK]))
    add(part,'freejoint')
    # Solid aluminium saddle plate. Two press-fit pins run flush through the plate.
    # The embedded shanks add only the density difference from aluminium.
    prism(part,'plate',outline(72,20,5),0,THICK,'mill',density='2700')
    for k,x in enumerate(ENDS):
        cyl(part,f'dowel{k}',(x,0,-SHANK/2),RAD,SHANK,'tool',density='7850',**ENGINEERING)
        cyl(part,f'insert{k}',(x,0,THICK/2),RAD,THICK,'tool',density='5150',contype='0',conaffinity='0',group='3')
        cyl(part,f'flush{k}',(x,0,THICK+.004),RAD,.008,'tool',**VIS)
        for side in [-1,1]:
            box(part,f'trim{k}_{side}',(x+side*15,0,THICK+.003),(.8,35,.006),'copper',**VIS)
    for b,prefix,top,l,wid in ((cradle,'rack',BOTTOM,83,36),(die,'seat',LIP-24,91,46)):
        prism(b,prefix+'foot',outline(l+4,wid+4,7),0,7,'bolt')
        prism(b,prefix+'base',outline(l,wid,6),7,top-6,'tool')
        prism(b,prefix+'band',outline(l,wid,6),top-6,top-4,'copper' if b is cradle else 'blue')
        prism(b,prefix+'deck',outline(l,wid,6),top-4,top,'bolt')
        for x in (-l+11,l-11):
            for y in (-wid+10,wid-10):
                z=top if b is cradle else LIP
                tag=f'{prefix}_{x}_{y}'
                cyl(b,tag,(x,y,z+.008),4.2,.016,'bolt',**VIS)
                cyl(b,tag+'r',(x,y,z+.024),3.3,.016,'tool',**VIS)
                a=np.arange(6)*np.pi/3
                prism(b,tag+'h',np.c_[x+1.9*np.cos(a),y+1.9*np.sin(a)],z+.032,z+.048,'bolt',**VIS)
    # A convex partition of the entire plate around the two open bores.
    # Each bore is circumscribed about the specified clearance circle. No hidden lead-in.
    z0=LIP-24
    for y in [-31,31]:
        box(die,f'deck{y}',(0,y,LIP-12),(182,30,24),'mill',**ENGINEERING)
    for a,b in [(-91,-64),(-32,32),(64,91)]:
        box(die,f'web{a}',((a+b)/2,0,LIP-12),(b-a,32,24),'mill',**ENGINEERING)
    ang=np.arange(SIDES)*2*np.pi/SIDES
    rays=np.c_[np.cos(ang),np.sin(ang)]
    inner=rays*(RAD+gap)/np.cos(np.pi/SIDES)
    outer=rays*16/np.max(np.abs(rays),axis=1)[:,None]
    for k,x in enumerate(ENDS):
        for i in range(SIDES):
            j=(i+1)%SIDES
            poly=np.array([inner[i],outer[i],outer[j],inner[j]])+[x,0]
            prism(die,f'bore{k}_{i}',poly,z0,LIP,'mill',**ENGINEERING)
    # Same frictional pads as in the last GPU trial, no attachments.
    for finger in ('Lleft_finger','Lright_finger'):
        for g in w.find(f".//body[@name='{finger}']").findall('geom'):
            if not g.get('class','').startswith('fingertip_pad_collision_'):continue
            g.set('name',finger+'_'+g.get('class'))
            add(xml.find('contact'),'pair',geom1=g.get('name'),geom2='plate',
                condim='4',friction='1.5 1.5 .005 .0001 .0001',
                solref='.02 1',solimp='.9 .95 .001 .5 2',solreffriction='.001 1')
    for name,pos,axes,fov in [
        ('top','.42 0 .94','1 0 0 0 1 0','26'),
        ('front','.42 -.95 .205','1 0 0 0 .13 1','24'),
        ('side','1.34 0 .34','0 1 0 -.28 0 1','31')]:
        w.find(f"camera[@name='{name}']").attrib.update(pos=pos,xyaxes=axes,fovy=fov)
    wrist_rgb(w)

def model(seed,guard=True,gap=GAP):
    if not np.isfinite(gap) or not .01<gap<1:raise ValueError("Invalid radial clearance in mm")
    def build(xml,w):
        return metal_scene(xml,w,indices=(),custom=lambda a,b:assembly(a,b,seed,gap))
    m=configure(scene(build),SUBSTEPS)
    card_grip(m,'firm_pad')
    if guard:
        # Keep the original 0..40 mm range. Engage the soft stop just before
        # the limit to contain the static deflection under the opening force.
        m.jnt_solref[7:9]=[.001,1]
        m.jnt_margin[7:9]=.0001
    return m

def readout(m,d):
    b=d.body('Twin')
    die=d.body('TwinDie')
    rot=b.xmat.reshape(3,3)
    shoulder=(b.xpos-die.xpos)*1000-[0,0,LIP]
    foot=np.array([[x,0,-SHANK] for x in ENDS])@rot.T+shoulder
    head=np.array([[x,0,0.] for x in ENDS])@rot.T+shoulder
    errors=np.linalg.norm((foot[:,:2]-np.array(ENDS)[:,None]*[1,0]),axis=1)
    head_errors=np.linalg.norm(head[:,:2]-np.array(ENDS)[:,None]*[1,0],axis=1)
    face=np.c_[outline(72,20,5),np.zeros(8)]@rot.T+shoulder
    return dict(left_xy_mm=errors[0],right_xy_mm=errors[1],left_depth_mm=-foot[0,2],
                right_depth_mm=-foot[1,2],max_axis_mm=max(*errors,*head_errors),
                face_gap_mm=max(abs(face[:,2])),grip_mm=1000*sum(d.qpos[7:9]),
                retreat_mm=1000*(d.site('L').xpos[2]-b.xpos[2])-THICK)

def score(m,frames,gap=GAP):
    d=mj.MjData(m)
    rows=[]
    for q in frames[-13:]:
        d.qpos[:]=q
        mj.mj_forward(m,d)
        rows.append(readout(m,d))
    ok=len(rows)==13 and all(r['max_axis_mm']<=gap and r['face_gap_mm']<=SEAT_TOL
        and all(abs(r[n]-SHANK)<=SEAT_TOL for n in ('left_depth_mm','right_depth_mm'))
        and r['grip_mm']>=75 and r['retreat_mm']>=30 for r in rows)
    return dict(success=bool(ok),**{k:float(v) for k,v in rows[-1].items()})

class DoublePin(GPU):
    def __init__(self,seed,out):
        from double_verify import audit
        m=model(seed)
        verification=audit(m)
        super().__init__(seed,model_factory=lambda _:m,output=out,task='Dual dowel insertion',
            model='Skydive desktop',wrist_rgb=True,substeps=SUBSTEPS,single_part=True,
            clearance_mm=GAP,grip_profile='firm_pad',pad_mu=1.5,nominal_close_n_per_finger=18,
            external_load_n=0,motion_limit_s=14,defer_hd=True,preview=True,double_pin=True,
            finger_guard=True)
        (self.folder/'fixture.json').write_text(json.dumps(verification,indent=2))
        self.micro=Microsteps(m,self.folder)
    def finish(self,result='NA'):
        self.micro.fp.close()
        scores=score(self.m,self.frames)
        scores['success']=bool(self.started and not self.failed and self.curve is None and scores['success'])
        (self.folder/'precision.json').write_text(json.dumps(scores,indent=2))
        return super().finish(scores['success'])
