"""Local MuJoCo variants of RoboDojo tasks. Dimensions below in mm."""
import numpy as np
import mujoco as mj
from task import Task, home

TITLES=dict(build_bridge='Build Bridge',fill_pen_holder='Fill Pen Holder',fill_egg_holder='Fill Egg Holder',insert_tubes='Insert Tubes',swap_blocks='Swap Blocks',build_tower='Build Tower')
BRIDGE=[(-305,-210),(-45,-210),(-280,-365)]
PENS=[(-306,-198),(-220,-198),(-306,-345),(-220,-345)]
CUP=(-68,-270)
TUBES=[(-300,-190),(-300,-280),(-300,-370)]
HOLES=[(-185,-275),(-110,-275),(-35,-275)]
MATS=[(-285,-220),(-85,-220),(-185,-355)]
BUTTON=(-45,-355)
PIECES=[(-310,-190),(-75,-190),(-225,-190),(5,-190),(-295,-290),(-35,-290),(-285,-380),(-50,-380)]
SIZES=[(32,36,44)]*4+[(138,42,30),(100,40,30),(82,38,30),(66,36,44)]
IVORY='0.97 .94 .83'
BLUE='.08 .38 .79'
RED='.92 .19 .09'
GREEN='.06 .64 .36'
GOLD='.98 .60 .09'
def mm(v):
    return ' '.join(str(i/1000) for i in v)

def build_scene(task,xml):
    parts=[]
    def geom(pos,size,color,name='',kind='box',extra=''):
        tag=f'name="{name}"' if name else ''
        parts.append(f'<geom {tag} type="{kind}" pos="{mm(pos)}" size="{mm(size)}" rgba="{color} 1" {extra}/>')
    def body(name,pos):
        parts.append(f'<body name="{name}" pos="{mm(pos)}"><freejoint/>')
    if task=='build_bridge':
        for i,(x,y) in enumerate(BRIDGE):
            half=(20,20,29) if i<2 else (81,21,16)
            body(f'beam{i}',(x,y,half[2]))
            geom((0,0,0),half,[BLUE,RED,IVORY][i],f'beam{i}',extra='mass=".075"')
            parts.append('</body>')
    elif task=='fill_pen_holder':
        # The X5 API maintains a vertical gripper, so present each pen end-down.
        for i,(x,y) in enumerate(PENS):
            body(f'pen{i}',(x,y,54))
            geom((0,0,0),(8,8.5,54),['.08 .10 .15',IVORY,'.13 .13 .17',GOLD][i],f'pen{i}','box','mass=".035" condim="6"')
            decor='contype="0" conaffinity="0" mass="0"'
            band=[IVORY,'.17 .27 .43',GOLD,GREEN][i]
            geom((0,0,44),(8.7,9),band,kind='cylinder',extra=decor)
            geom((0,0,-48),(8.6,5),'.14 .15 .18' if i<2 else IVORY,kind='cylinder',extra=decor)
            if i==2:geom((0,-8.5,35),(2,1,14),GOLD,extra=decor)
            parts.append('</body>')
        body('cup',(*CUP,3))
        geom((0,0,0),(46,30,3),'.08 .27 .30','floor_cup',extra='mass=".13"')
        for sign in (-1,1):
            geom((44*sign,0,35),(2,30,32),'.16 .55 .58',extra='mass=".017"')
            geom((0,28*sign,35),(42,2,32),'.16 .55 .58',extra='mass=".017"')
        geom((101,0,35),(55,6,5),'.08 .27 .30',extra='mass=".004"')
        geom((166,0,35),(10,14,19),RED,'cup',extra='mass=".012"')
        parts.append('</body>')
    elif task=='insert_tubes':
        geom((-110,-275,3),(115,38,3),'.11 .24 .31','tray')
        for x,y in HOLES:
            for j in range(16):
                a=j*np.pi/8
                geom((x+23*np.cos(a),y+23*np.sin(a),32),(4,5.4,26),'.15 .51 .58',extra=f'euler="0 0 {a}"')
        for i,(x,y) in enumerate(TUBES):
            body(f'tube{i}',(x,y,50))
            geom((0,0,0),(14,50),[BLUE,GOLD,RED][i],f'tube{i}','cylinder','mass=".055" condim="6"')
            geom((0,0,49),(15,2),IVORY,kind='cylinder',extra='contype="0" conaffinity="0" mass="0"')
            parts.append('</body>')
    elif task=='swap_blocks':
        for i,(x,y) in enumerate(MATS):
            geom((x,y,2),(39,39,2),[IVORY,IVORY,'.29 .38 .46'][i],f'mat{i}')
        x,y=BUTTON
        geom((x,y,8),(33,8),'.15 .17 .21',kind='cylinder')
        parts.append(f'<body name="switch" pos="{mm((x,y,35))}"><joint name="press" type="slide" axis="0 0 -1" range="0 .012" stiffness="400" damping="6"/>')
        geom((0,0,0),(24,6),GOLD,'button','cylinder','mass=".035"')
        parts.append('</body>')
        for i,(x,y) in enumerate(MATS[:2]):
            body(f'block{i}',(x,y,25))
            geom((0,0,0),(21,21,21),[RED,BLUE][i],f'block{i}',extra='mass=".067"')
            parts.append('</body>')
    elif task=='build_tower':
        verts=[(x,y,z) for y in (-18,18) for x,z in [(-32,-20),(32,-20),(0,22)]]
        xml=xml.replace('<asset>',f'<asset><mesh name="roof" vertex="{mm(sum(verts,()))}"/>')
        for i,((x,y),size) in enumerate(zip(PIECES,SIZES)):
            body(f'piece{i}',(x,y,size[2]/2))
            if i==7:
                parts.append(f'<geom name="piece7" type="mesh" mesh="roof" mass=".037" rgba="{GREEN} 1"/>')
                geom((0,0,-21),(33,18,1),GREEN,'roof_base',extra='mass=".003"')
            else:
                geom((0,0,0),np.array(size)/2,([IVORY]*4+['.66 .31 .13',GOLD,BLUE])[i],f'piece{i}',extra='mass=".065"')
            parts.append('</body>')
    else: raise ValueError(task)
    return (xml[:xml.index('<body name="objects"')]+'\n'.join(parts)+xml[xml.index('<body name="Lbase"'):]).replace('Fill egg holder',task)

class Challenge(Task):
    def __init__(self,m,task):
        self.task=task
        prefix,n={'build_bridge':('beam',3),'fill_pen_holder':('pen',4),'insert_tubes':('tube',3),'swap_blocks':('block',2),'build_tower':('piece',8)}[task]
        self.objects=[prefix+str(i) for i in range(n)]
        if task=='fill_pen_holder':self.objects.append('cup')
        self.ids=[m.geom(v).id for v in self.objects]
        self.pads={m.geom(a+'pad'+j).id for a in 'LR' for j in '78'}
        self.table=next(i for i in range(m.ngeom) if m.geom_type[i]==mj.mjtGeom.mjGEOM_BOX and m.geom_size[i,0]>.7)
        super().__init__(m)

    def reset(self):
        self.points=self.streak=self.stage=self.age=self.last=0
        self.down=self.invalid=False
        self.lifted=set()
        if self.task=='insert_tubes':
            self.lift_ticks=np.zeros((3,2),int)
            self.fingers=[[self.m.geom(a+'pad'+n).id for n in '78'] for a in 'LR']
        self.layout=[0,1]
        mj.mj_resetData(self.m,self.d)
        self.d.qpos[-16:]=home
        self.d.ctrl[:]=home
        self.ticks=0
        self.run(200)

    @property
    def score(self):
        if self.task=='insert_tubes' and self.points<100:
            return self.points+len(self.lifted)
        return self.points

    def evaluate(self):
        d=self.d
        self.links={frozenset(pair) for pair in d.contact.geom}
        self.p=np.array([d.body(n).xpos for n in self.objects])*1000
        self.rot=np.array([d.body(n).xmat for n in self.objects])
        self.stable=[]
        for i,name in enumerate(self.objects):
            v=d.qvel[self.m.body(name).dofadr[0]:][:6]
            self.stable.append(self.rot[i,8]>.985 and np.linalg.norm(v[:3])<.008 and np.linalg.norm(v[3:])<.18
                and all(not self.touch(i,p) for p in self.pads))
        points,complete=getattr(self,self.task)()
        opened=min(d.qpos[-16:][[6,7,14,15]])>.026
        points=points if opened else 0
        self.age=self.age+1 if points==self.last else 1
        self.last=points
        if self.age>=20 or points<self.points:self.points=points
        done=complete and max(abs(d.qpos[-16:]-home))<.003 and max(abs(d.qvel[-16:]))<.03
        self.streak=self.streak+1 if done else 0
        if self.streak>=20:self.points=100

    def touch(self,i,g):
        return (frozenset((self.ids[i],g)) in self.links or
                i==7 and frozenset((self.m.geom('roof_base').id,g)) in self.links)

    def build_bridge(self):
        a,b,deck=self.p
        pillars=[self.stable[i] and self.touch(i,self.table) for i in (0,1)]
        gap=abs(a[0]-b[0])
        aligned=all(pillars) and 85<=gap<=122 and abs(a[1]-b[1])<10
        loaded=aligned and self.stable[2] and abs(self.rot[2,0])>.985 and abs(deck[2]-74)<3 and (
                np.linalg.norm(deck[:2]-(a[:2]+b[:2])/2)<9 and all(self.touch(2,k) for k in self.ids[:2]))
        return (90 if loaded else 30 if aligned else 0),loaded

    def fill_pen_holder(self):
        base=self.p[4]
        R=self.rot[4].reshape(3,3)
        if R[2,2]<.96 or not frozenset((self.m.geom('floor_cup').id,self.table)) in self.links:
            return 0,False
        count=0
        for i in range(4):
            axis=self.rot[i].reshape(3,3)[:,2]
            end=R.T@(self.p[i]-54*axis-base)
            if axis@R[:,2]<.707 or not 0<=end[2]<=32 or np.linalg.norm(end[:2])>35:continue
            if abs(end[0])>34 or abs(end[1])>19 or any(self.touch(i,k) for k in self.pads):continue
            v=self.d.qvel[self.m.body(self.objects[i]).dofadr[0]:][:6]
            if np.linalg.norm(v[:3])<.008 and np.linalg.norm(v[3:])<.2:count+=1
        return [0,10,25,40,90][count],count==4 and self.stable[4]

    def check_lift(self,i):
        # Cylinder's lowest point, including tilt. Five 100 Hz checks reject bumps.
        if i in self.lifted:return
        axis=self.rot[i,6:9]
        bottom=self.p[i,2]-50*abs(axis[2])-14*np.hypot(*axis[:2])
        for arm,pair in enumerate(self.fingers):
            held=bottom>=5 and all(self.touch(i,g) for g in pair)
            self.lift_ticks[i,arm]=self.lift_ticks[i,arm]+1 if held else 0
            if self.lift_ticks[i,arm]>=5:self.lifted.add(i)

    def insert_tubes(self):
        slots=set()
        for i,p in enumerate(self.p):
            self.check_lift(i)
            if self.stable[i] and abs(p[2]-56)<2 and self.touch(i,self.m.geom('tray').id):
                for j,h in enumerate(HOLES):
                    if np.linalg.norm(p[:2]-h)<6:slots.add(j)
        return min(len(slots),2)*20,len(slots)==3

    def swap_blocks(self):
        for i,p in enumerate(self.p):
            if p[2]>55 and any(self.touch(i,pad) for pad in self.pads):self.lifted.add(i)
        def placed(i,j):
            return self.stable[i] and np.linalg.norm(self.p[i,:2]-MATS[j])<10 and self.touch(i,self.m.geom(f'mat{j}').id)
        press=self.d.joint('press').qpos[0]
        if not self.down and press>.009:
            self.down=True
            choices=[(0,2),(1,2)] if self.stage==0 else [(1-self.first,self.first)] if self.stage==1 else [(self.first,1-self.first)] if self.stage==2 else []
            valid=[(i,j) for i,j in choices if self.lifted=={i} and placed(i,j) and placed(1-i,self.layout[1-i])]
            if not valid or not any(frozenset((pad,self.m.geom('button').id)) in self.links for pad in self.pads):self.invalid=True
            elif not self.invalid:
                i,j=valid[0]
                if not self.stage:self.first=i
                self.layout[i]=j
        if self.down and press<.002:
            self.down=False
            if not self.invalid:self.stage+=1
            self.lifted.clear()
        return 0,self.stage==3 and not self.invalid and not self.down and not self.lifted and placed(0,1) and placed(1,0)

    def build_tower(self):
        p=self.p
        def centered(i,xy):
            return self.stable[i] and abs(self.rot[i,0])>.98 and np.linalg.norm(p[i,:2]-xy)<9
        def bridge(i,a,b,base):
            return (self.stable[a] and self.stable[b] and abs(p[a,1]-p[b,1])<8
                and abs(p[a,0]-p[b,0])>40 and centered(i,(p[a,:2]+p[b,:2])/2)
                and all(self.touch(k,base) and self.touch(i,self.ids[k]) for k in [a,b]))
        best=0
        for a in (0,2):
            for b in (1,3):
                if not bridge(4,a,b,self.table):continue
                best=10
                if not (bridge(5,2-a,4-b,self.ids[4]) and centered(5,p[4,:2])):continue
                return 30,all(centered(i,p[i-1,:2]) and self.touch(i,self.ids[i-1]) for i in (6,7))
        return best,False
