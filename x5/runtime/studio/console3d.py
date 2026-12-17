"""Tk Desk port of JIAjindou/panda-control-analysis 4fc0dbd console3d.py for dual X5."""
import tkinter as tk
import json
import time
import sys
from pathlib import Path
import numpy as np
import mujoco as mj
from x5_session import Session,Movie,MOTION_SPEED
from datetime import datetime
from challenges import TITLES
import secrets
VIEWS=['top','front','side']
W,H=960,720
def unproject(cal,depth,u,v):
    local=np.linalg.solve(cal['K'],[u,v,1])*depth[v,u]
    return cal['R']@local+cal['origin']
from route import parse
import threading
import copy
from dataclasses import replace

BG='#101922'
PANEL='#1b2936'
INK='#eff6fa'
DIM='#abc1d1'
MINT='#54dfbb'
GOLD='#ffc067'
ROOT=Path(__file__).resolve().parent

def height_at_row(cal,xy,row):
    """Intersect the projected image row with the vertical line at requested XY."""
    P=cal['K']@cal['R'].T
    normal=P[1]-row*P[2]
    return 1000*(normal@(cal['origin']-np.r_[xy/1000,0]))/normal[2]

class Desk:
    def __init__(self,root,batch):
        self.batch=batch
        self.s=batch.session()
        self.arm=0
        self.live=self.s.arms[0]
        self.jog=self.s.interface=='JOG'
        self.route=self.s.interface=='ROUTE'
        trial=True
        route=self.route
        self.r=root
        root.title('X5 / '+self.s.interface+'   |   '+TITLES[batch.task]+'   '+str(batch.index+1)+' / '+str(len(batch.modes)))
        root.configure(bg=BG)
        self.m=self.s.b.m
        self.d=mj.MjData(self.m)
        self.renderer=mj.Renderer(self.m,H,W)
        self.movie=None
        self.ended=False
        self.saved=[('','',[]),('','',[])]
        self.photos={}
        self.maps={}
        self.canvases={}
        self.cal={}
        self.quick=False
        self.trial=trial
        self.fields=[]
        if not self.jog:root.bind('<Escape>',lambda _:self.pause())
        root.protocol('WM_DELETE_WINDOW',self.close)
        head=self.row(root)
        self.label(head,'X5   /   JOG' if self.jog else 'X5   /   ROUTE' if route else 'X5   /   LIVE RETARGET',17,MINT)
        self.title=self.label(head,'',12)
        self.status=self.label(head,'READY',13,GOLD)
        self.status.pack_configure(side='right')
        self.modes={}
        self.tasks={}
        self.title.bind('<Button-1>',lambda _:self.select(1-self.arm))
        root.bind('<Control-1>',lambda _:self.select(0))
        root.bind('<Control-2>',lambda _:self.select(1))
        root.bind('<Control-h>',lambda _:self.pose('home'))
        root.bind('<Control-r>',lambda _:self.pose('ready'))
        views=self.row(root)
        self.width=min(480,(root.winfo_screenwidth()-85)//3,max(320,(root.winfo_screenheight()-(470 if route else 390))*4//3))
        self.height=self.width*3//4
        for name in VIEWS:
            c=tk.Canvas(views,width=self.width,height=self.height,highlightthickness=0,bg=PANEL)
            c.pack(side='left',padx=3)
            if not self.jog and self.batch.allow_depth:c.bind('<Button-1>',lambda e,n=name:self.pick(n,e))
            self.canvases[name]=c
        line=self.row(root)
        self.tcp=self.label(line,'',12,MINT)
        self.grip=self.label(line,'',12)
        self.info=self.label(line,'',12,GOLD)
        self.tcp.bind('<Button-1>',lambda _:self.pose('home' if self.live.ready else 'ready'))
        if self.jog:self.setup_jog(root)
        elif route:
            self.setup_route(root)
        else:
            self.label(self.row(root),'TOP: move XY   |   FRONT: inspect only   |   SIDE: move Z   •   Green = live path   /   Orange = draft',11,DIM)
            inputs=self.row(root)
            for name in ('X','Y','Z','Seconds'):
                self.label(inputs,name,12)
                e=tk.Entry(inputs,width=8,font=('Helvetica',14),bg='#293e50',fg=INK,insertbackground=INK,relief='flat')
                e.pack(side='left',ipady=5)
                e.bind('<KeyRelease>',lambda _:self.preview())
                self.fields.append(e)
            self.button(inputs,'Use TCP',self.use_tcp)
            self.button(inputs,'Z +25',lambda:self.shift(25))
            self.button(inputs,'Z -25',lambda:self.shift(-25))
            controls=self.row(root)
            self.label(controls,'02',12,MINT)
            self.button(controls,'Retarget',self.move,MINT)
            self.button(controls,'Close grip',lambda:self.hand('close'))
            self.button(controls,'Open grip',lambda:self.hand('open'))
            self.button(controls,'Pause / ESC',self.pause,GOLD)
            self.button(controls,'Resume',self.resume)
            self.button(controls,'Reset',self.reset)
            fast=self.row(root)
            self.quick_label=self.label(fast,'Inspect',11,MINT)
            self.button(fast,'Live / Inspect',self.toggle)
            self.button(fast,'Lift 160',lambda:self.vertical(160))
            self.button(fast,'Grasp Z 25',lambda:self.vertical(25))
            self.button(fast,'Place Z 32',lambda:self.vertical(32))
            self.label(fast,'Live keeps other target axes. Enter = Retarget',10,DIM)
            root.bind('<Return>',lambda _:self.move())
        self.log=self.label(self.row(root),'',11,INK)
        if not route and not self.jog:self.label(self.row(root),'Quintic  |  500 Hz simulation  |  Retarget while moving. Grip acts immediately. No automatic avoidance.',10,DIM)
        self.quick=not self.route and not self.jog
        self.snapshot()
        if self.quick:
            self.quick_label.config(text='LIVE')
            self.set_fields(self.xyz(),1.2)
        if self.jog:self.log.config(text='Select an arm, click Ready, then choose a step and click a direction. Camera views are read-only.')
        elif route:self.log.config(text='Plan the full sequence per arm. Run / Update once. Patch future rows while moving if needed.')
        else:self.log.config(text='Click TCP for Ready / Home   |   Click task title to switch arm   |   Ctrl+1 / Ctrl+2')
        self.draw()
        root.update_idletasks()
        root.resizable(False,False)
        self.worker=threading.Thread(target=self.s.run,daemon=True)
        self.worker.start()
        root.after(120,self.start_record)

    def start_record(self):
        if self.ended:return
        self.movie=Movie(self.r,self.s.path)
        self.tick()

    def setup_speed(self,timing):
        self.label(timing,'Speed ×',10,DIM)
        self.speed=tk.Entry(timing,width=5,font=('Courier',11),bg=PANEL,fg=INK,insertbackground=MINT)
        self.speed.pack(side='left')
        self.speed.insert(0,str(self.batch.fixed_speed or MOTION_SPEED))
        if self.batch.fixed_speed is not None:self.speed.configure(state='readonly')

    def read_speed(self):
        try:
            rate=float(self.speed.get())
            if .25<=rate<=5:return rate
        except ValueError:
            pass
        raise ValueError('Use speed 0.25 to 5')

    def setup_jog(self,root):
        bar=self.row(root)
        self.label(bar,'Arm',12,MINT)
        self.arm_buttons=[self.button(bar,name,lambda j=j:self.select(j)) for j,name in enumerate(('Left arm','Right arm'))]
        self.arm_buttons[0].config(bg=MINT,fg=BG)
        self.jog_pending=False
        self.jog_buttons={}
        def add(row,cmd,name):
            self.jog_buttons[cmd]=self.button(row,name,lambda:self.jog_action(cmd))
        add(bar,'ready','Ready')
        add(bar,'home','Home')
        add(bar,'open','Open')
        add(bar,'close','Close')
        add(bar,'wait','Wait')
        bar=self.row(root)
        self.label(bar,'Step (mm)',12,MINT)
        self.step_buttons={n:self.button(bar,str(n),lambda n=n:self.choose_step(n)) for n in [1,2,5,10,20,50]}
        self.choose_step(10)
        self.setup_speed(bar)
        bar=self.row(root)
        self.label(bar,'Move',12,MINT)
        for cmd,name in [('left','Left  -X'),('right','Right  +X'),('forward','Forward  +Y'),('back','Back  -Y'),('up','Up  +Z'),('down','Down  -Z')]:
            add(bar,cmd,name)

    def choose_step(self,n):
        self.delta=n
        for k,b in self.step_buttons.items():b.config(bg=MINT if k==n else PANEL,fg=BG if k==n else INK)

    def jog_action(self,cmd):
        if self.ended or self.jog_pending or self.s.jog is not None:return
        try:
            rate=self.read_speed() if cmd in ('left','right','forward','back','up','down') else None
            self.s.command(self.arm,cmd,self.delta,speed=rate)
            self.jog_pending=True
            self.log.config(text=f'{"LR"[self.arm]}   /   {cmd}    ·    {self.delta} mm')
        except ValueError as e:self.log.config(text=str(e))

    def setup_route(self,root):
        self.landmark=self.label(self.row(root),'',11,DIM)
        panel=self.row(root)
        self.editor=tk.Text(panel,width=38,height=9,font=('Courier',11),bg=PANEL,fg=INK,
                            insertbackground=INK,undo=True,wrap='none',padx=8,pady=4)
        self.editor.pack(side='left')
        self.editor.tag_configure('locked',foreground='#92a1ae')
        self.editor.tag_configure('active',background='#135c50')
        side=tk.Frame(panel,bg=BG)
        side.pack(side='left',fill='both',expand=True)
        self.progress=self.label(self.row(side),'',11,MINT)
        bar=self.row(side)
        self.button(bar,'Run / Update',self.submit_route,MINT)
        self.button(bar,'Pause',self.pause)
        self.button(bar,'Resume',self.resume)
        self.button(bar,'Reset',self.reset)

        timing=self.row(side)
        self.setup_speed(timing)
        self.route_base=[]
        self.label(timing,'Patch:   #   X   Y   Z   seconds   action',10,DIM)
        edit=self.row(side)
        self.patch=tk.Entry(edit,width=34,font=('Courier',11),bg=PANEL,fg=INK,insertbackground=MINT)
        self.patch.pack(side='left',ipady=5,padx=6)
        self.button(edit,'Update row',self.patch_row,GOLD)
        self.patch.bind('<Return>',self.patch_row)
        self.editor.bind('<Control-Return>',self.submit_route)
        if sys.platform=='darwin':self.editor.bind('<Command-Return>',self.submit_route)
        root.bind('<Control-l>',lambda _:self.editor.focus_set())
        root.bind('<Control-k>',lambda _:self.patch.focus_set())
        self.editor.focus_set()

    def commit_route(self,points,cmd="route"):
        rate=self.read_speed()
        scaled=[replace(p,seconds=p.seconds/rate) for p in points]
        if min(p.seconds for p in scaled)<.04:
            raise ValueError('Each movement needs at least 40 ms')
        raw='\n'.join(' '.join(map(str,(*p.xyz,p.seconds,p.action))) for p in points)
        self.s.command(self.arm,cmd,[raw,rate])
        self.route_base=points
        dt=self.live.dt
        return sum(round(p.seconds/dt)*dt+.7*(p.action in ('open','close')) for p in self.live.plan)

    def patch_row(self,event=None):
        try:
            no,line=self.patch.get().strip().split(maxsplit=1)
            n=int(no)
            if self.live.curve is None:
                raise ValueError('No active route. Submit the next complete plan with Run / Update.')
            original=list(self.route_base)
            if not 1<=n<=len(original):
                raise ValueError('Choose an existing row number.')
            original[n-1]=parse(line,minimum=1)[0]
            draft=self.editor.get('1.0','end-1c').rstrip().splitlines()
            if len(draft)!=len(original) or any(not row.strip() for row in draft):
                raise ValueError('Draft row count changed. Use Run / Update for a full revision.')
            self.commit_route(original,"patch")
            # Replace only the patched line. Retain other draft edits in the full plan.
            self.editor.replace(f'{n}.0',f'{n}.end',line)
            self.editor.see(f'{n}.0')
            self.patch.delete(0,'end')
            self.log.config(text=f'Row {n} updated. Remaining path re-optimized.')
        except (ValueError,np.linalg.LinAlgError) as e:
            self.log.config(text='Patch rejected: '+str(e)[:100])
        return 'break'

    def submit_route(self,event=None):
        try:
            raw=self.editor.get('1.0','end').strip()
            if any(not s.strip() for s in raw.splitlines()):
                raise ValueError('Remove blank lines before submitting.')
            points=parse(raw)
            duration=self.commit_route(points)
            self.log.config(text=f'{len(points)} waypoints  |  {duration:.3f} s planned  |  Grey rows locked. Green curve = remaining path.')
        except (ValueError,np.linalg.LinAlgError) as e:
            self.log.config(text='Rejected: '+str(e)[:100])
        return 'break'

    def row(self,parent):
        f=tk.Frame(parent,bg=BG)
        f.pack(fill='x',padx=13,pady=4)
        return f

    def label(self,f,text,size,color=INK):
        w=tk.Label(f,text=text,font=('Helvetica',size),bg=BG,fg=color)
        w.pack(side='left',padx=8)
        return w

    def button(self,f,text,fn,color=PANEL):
        b=tk.Label(f,text=text,font=('Helvetica',11,'bold'),bg=color,
                   fg=INK if color==PANEL else BG,padx=10,pady=7,cursor='hand2')
        b.bind('<Button-1>',lambda _:fn())
        b.pack(side='left',padx=4)
        return b

    def select(self,i):
        if self.ended or i==self.arm:return
        if self.route:
            self.saved[self.arm]=(self.editor.get('1.0','end-1c'),self.patch.get(),self.route_base)
            text,patch,self.route_base=self.saved[i]
            self.editor.delete('1.0','end');self.editor.insert('1.0',text)
            self.patch.delete(0,'end');self.patch.insert(0,patch)
        self.arm=i
        if self.jog:
            for k,b in enumerate(self.arm_buttons):b.config(bg=MINT if k==i else PANEL,fg=BG if k==i else INK)
        self.live=self.s.arms[i]
        self.snapshot()
        if self.fields:self.set_fields(self.target_mm() if self.live.ready else self.xyz())
        self.draw()

    def reset(self):
        if self.s.started:
            self.log.config(text='Reset locked during a timed trial. Use TCP to return Home.')
        elif self.route:
            self.editor.delete('1.0','end');self.patch.delete(0,'end')
        elif self.fields:self.set_fields(self.xyz(),1.2)

    def pose(self,cmd):
        if self.jog:return self.jog_action(cmd)
        try:
            self.s.command(self.arm,cmd)
            if self.fields and cmd=='ready':self.set_fields(self.target_mm())
            self.log.config(text=cmd.upper())
        except ValueError as e:self.log.config(text=str(e))
        return 'break'

    def toggle(self):
        self.quick=not self.quick
        self.quick_label.config(text='LIVE' if self.quick else 'Inspect')

    def target_mm(self):
        with self.live.lock:
            l=self.live
            return (l.curve.goal if l.curve else l.hold)*1000

    def vertical(self,z,source=None):
        xyz=self.target_mm()
        xyz[2]=z
        self.set_fields(xyz)
        self.move(xyz,source=source)

    def xyz(self):
        b=self.d.body('LR'[self.arm]+'6')
        return (b.xpos+.144*b.xmat[::3])*1000

    def set_fields(self,xyz,seconds=None):
        values=list(xyz)
        if seconds is not None:values.append(seconds)
        for e,v in zip(self.fields,values):
            e.delete(0,'end')
            e.insert(0,str(round(float(v),2)))
        self.preview()

    def use_tcp(self):
        self.set_fields(self.xyz())

    def read(self):
        vals=np.array([float(e.get()) for e in self.fields])
        if not np.isfinite(vals).all():raise ValueError('Enter finite numbers')
        return vals[:3],vals[3]

    def shift(self,amount):
        try:self.set_fields(self.read()[0]+[0,0,amount])
        except ValueError:self.log.config(text='Check XYZ and duration')

    def pick(self,name,event):
        if self.ended or self.jog or not self.batch.allow_depth:return
        u=min(W-1,int(event.x*W/self.width))
        v=min(H-1,int(event.y*H/self.height))
        if self.quick and name=='side':
            # Match the displayed ruler, independent of background depth.
            self.vertical(height_at_row(self.cal[name],self.target_mm()[:2],v),source='side')
            return
        self.renderer.update_scene(self.d,camera=name)
        self.renderer.enable_depth_rendering()
        depth=self.renderer.render()
        point=unproject(self.cal[name],depth,u,v)*1000
        with self.s.lock:
            if self.s.reason:return
            tr=self.s.trace
            tr.extra['depth_queries']+=1
            tr.event('depth_query',arm='LR'[self.arm],camera=name,u=u,v=v,
                     depth_m=float(depth[v,u]),xyz_mm=point.tolist(),frame_time_s=float(self.d.time))
        if self.quick and name=='top':
            point[2]=self.target_mm()[2]
            self.set_fields(point)
            self.move(point,source="top")
            return
        if not self.route:self.set_fields(point)
        self.log.config(text='Surface from %s  [%d, %d]    •    XYZ mm:  %.1f   %.1f   %.1f    •    Edit Z for clearance before moving.'%(name,u,v,*point))

    def preview(self):
        if self.ended or self.jog:return
        for name,c in self.canvases.items():
            c.delete('plan')
            if name not in self.cal:continue
            try:dest=self.xyz() if self.route else self.read()[0]
            except ValueError:continue
            cal=self.cal[name]
            def project(x):
                a=cal['K']@cal['R'].T@(x/1000-cal['origin'])
                return (a[:2]/max(a[2],.001)+.5)*[self.width/W,self.height/H]
            if name=='side' and self.quick:
                q=self.target_mm()
                for z in (25,60,95,130,165,200,235,270,305):
                    q[2]=z
                    _,h=project(q)
                    c.create_rectangle(self.width-46,h-8,self.width,h+8,fill=BG,outline='',tags='plan')
                    c.create_text(self.width-23,h,text=str(z),fill=INK,font=('Helvetica',9),tags='plan')
            if self.path:
                coords=np.array([project(q) for q in self.path]).flatten().tolist()
                c.create_line(*coords,fill='#053132',width=5,tags='plan')
                c.create_line(*coords,fill=MINT,width=3,tags='plan')
            if self.route:
                for number,point in self.markers:
                    x,y=project(point)
                    c.create_oval(x-7,y-7,x+7,y+7,fill=BG,outline=GOLD,tags='plan')
                    c.create_text(x,y,text=str(number),fill=GOLD,font=('Helvetica',8),tags='plan')
                continue
            x,y=project(dest)
            c.create_oval(x-7,y-7,x+7,y+7,outline=BG,width=4,tags='plan')
            c.create_oval(x-7,y-7,x+7,y+7,outline=GOLD,width=2,tags='plan')

    def draw(self):
        d=self.d
        for name,c in self.canvases.items():
            i=self.m.camera(name).id
            f=H/2/np.tan(np.deg2rad(self.m.cam_fovy[i])/2)
            self.cal[name]=dict(K=np.array([[f,0,(W-1)/2],[0,f,(H-1)/2],[0,0,1]]),
                R=d.cam_xmat[i].reshape(3,3)*[1,-1,-1],origin=d.cam_xpos[i].copy())
            r=self.renderer
            r.update_scene(d,camera=name)
            r.disable_depth_rendering()
            rgb=r.render()
            small=rgb[np.arange(self.height)[:,None]*H//self.height,np.arange(self.width)*W//self.width]
            data=f'P6\n{self.width} {self.height}\n255\n'.encode()+small.tobytes()
            self.photos[name]=tk.PhotoImage(data=data,format='PPM')
            c.delete('all')
            c.create_image(0,0,image=self.photos[name],anchor='nw')
            c.create_rectangle(5,5,84,29,fill=BG,outline='')
            c.create_text(44,17,text=name.upper(),fill=INK,font=('Helvetica',10,'bold'))
        self.preview()
        self.tcp.config(text='TCP mm    X %.1f     Y %.1f     Z %.1f'%tuple(self.xyz()))
        mask=self.s.trace.masks[self.arm]
        self.grip.config(text='Grip  %.1f mm   |   %s'%(sum(d.qpos[-16:][self.arm*8+6:self.arm*8+8])*1000,'Both contacts' if mask else 'No dual contact'))
        left=max(0,self.s.limit-int(time.monotonic()-self.s.started)) if self.s.started else self.s.limit
        self.info.config(text='Step %d    %.2f s    |    %02d:%02d'%(self.s.b.actions,self.s.b.elapsed*.002,left//60,left%60))
        self.title.config(text=TITLES[self.s.b.task]+'   /   '+('Left' if not self.arm else 'Right') +'   |   '+str(self.batch.index+1)+'/'+str(len(self.batch.modes)))
        if self.route:self.landmark.config(text='Full route: X Y Z mm, seconds, pass/stop/close/open   |   Ctrl+Enter submit   |   Ctrl+1/2 arms   |   Ctrl+K patch')

    def move(self,point=None,source=None):
        if self.jog:return
        try:
            xyz,T=self.read()
            if point is not None:xyz=point
            self.s.command(self.arm,'target',[*xyz,T],source)
            self.log.config(text='New target    %.1f   %.1f   %.1f mm   |   %.2f s'%(*xyz,T))
        except ValueError as e:
            self.log.config(text=str(e))

    def hand(self,closed):
        try:
            self.s.command(self.arm,closed)
        except ValueError as e:
            self.log.config(text=str(e))

    def pause(self):
        try:self.s.command(self.arm,'pause')
        except ValueError as e:self.log.config(text=str(e))
    def resume(self):
        try:self.s.command(self.arm,'resume')
        except ValueError as e:self.log.config(text=str(e))

    def snapshot(self):
        l=self.live
        with l.lock:
            d=self.s.b.d
            self.d.qpos[:]=d.qpos
            self.d.qvel[:]=d.qvel
            self.d.time=d.time
            self.active=l.curve is not None
            curve=l.curve
            t=l.index*l.dt if self.active else 0
            state='STOPPED' if l.error else 'PAUSED' if self.s.paused else 'MOVING' if self.active or l.joint else ('READY' if l.ready else 'HOME')
            label=f'{state}   /   {l.edits} edits'
            if self.active:
                label+=f'   {curve.T-t:.1f}s left'
            if self.route:
                tail=list(l.tail)
                self.markers=[(i+1,p.pos*1000) for i,p in enumerate(l.plan) if i>=l.done]
                locked=l.done+int(self.active and not l.dwelling and (l.count-l.index)*l.dt<.25)
                progress=f'{l.done}/{len(l.plan)} reached    |    {l.edits} edits'
                if self.active:
                    progress+=f'    |    Row {l.done+1}' if not l.dwelling else '    |    Grip hold'
                    progress+=f'    |    {(curve.T-t):.2f} s'
                    progress+=f'    |    Patch {locked+1}+' if locked<len(l.plan) else '    |    Locked'
                label=state+'   '+str(l.done)+' / '+str(len(l.plan))
            error=l.error
        if self.route:
            self.progress.config(text=progress)
            self.editor.tag_remove('locked','1.0','end')
            self.editor.tag_remove('active','1.0','end')
            self.editor.tag_add('locked','1.0',f'{locked+1}.0')
            if self.active and locked==l.done and self.markers:
                self.editor.tag_add('active',f'{locked+1}.0',f'{locked+2}.0')
        if self.jog:label='MOVING' if self.s.jog is not None else ('READY' if l.ready else 'HOME')
        self.status.config(text=label)
        if error:self.log.config(text=error)
        self.path=[curve.at(u)[0]*1000 for u in np.linspace(t,curve.T,24)] if curve else []
        if self.route:
            for piece in tail:
                self.path.extend(piece.at(u)[0]*1000 for u in np.linspace(0,piece.T,10)[1:])
        mj.mj_forward(self.m,self.d)

    def tick(self):
        if self.ended:return
        with self.s.lock:
            self.snapshot()
            finished=self.jog and self.s.jog is None
        self.draw()
        if finished:self.jog_pending=False
        if self.movie.bad:self.log.config(text='VIDEO ERROR')
        if self.s.reason:
            self.finish()
            return
        self.movie.snap()
        self.r.after(38,self.tick)

    def finish(self):
        if self.ended:return
        self.ended=True
        self.worker.join()
        self.status.config(text=f'{self.s.reason.upper()}   /   {self.s.b.t.score}')
        self.r.update_idletasks()
        video=self.movie.close() if self.movie else False
        self.s.finish(video)
        self.renderer.close()
        for canvas in self.canvases.values():canvas.unbind('<Button-1>')
        self.batch.scores.append((('JOG' if self.s.b.mode=='A' else self.s.b.mode),self.s.b.t.score,video))
        if self.s.reason=='interrupted':
            self.log.config(text='Interrupted '+self.s.error)
        elif self.batch.index+1<len(self.batch.modes):
            self.r.after(1000,self.batch.advance)
        else:
            groups=[self.batch.scores[i:i+self.batch.period] for i in range(0,len(self.batch.scores),self.batch.period)]
            self.log.config(text='Trials complete   '+'    |    '.join(TITLES[task]+'  '+' / '.join(str(v) if ok else 'VIDEO ERROR' for _,v,ok in group) for task,group in zip(self.batch.tasks,groups)))
    def close(self):
        if not self.ended:
            with self.s.lock:self.s.reason='interrupted'
            self.finish()
        self.r.destroy()

class Batch:
    def __init__(self,root,ui,task,modes,allow_depth=True,fixed_speed=None,**kwargs):
        self.root=root
        self.ui=ui
        self.allow_depth=allow_depth
        self.fixed_speed=fixed_speed
        groups={'all':['fill_egg_holder','insert_tubes','build_bridge','fill_pen_holder'],
                'final_20':['fill_egg_holder','insert_tubes','stacked_bridge','narrow_pen_holder'],
                'hard_pair':['stacked_bridge','narrow_pen_holder']}
        self.tasks=groups.get(task,[task])
        self.period=len(modes)
        self.modes=modes*len(self.tasks)
        self.index=-1
        self.scores=[]
        self.kwargs=kwargs
        self.key=time.strftime('%Y%m%d_%H%M%S_')+'adjustable_'+('JOG_MIXED' if ui=='MIXED' else ui)+'_'+secrets.token_hex(3)
        self.advance()
    def advance(self):
        for child in self.root.winfo_children():child.destroy()
        for key in ['<Escape>','<Return>','<Control-l>','<Control-k>','<Command-Return>','<Control-Return>']:
            self.root.unbind(key)
        self.index+=1
        self.task=self.tasks[self.index//self.period]
        if self.index % self.period==0:
            self.task_started=datetime.now().astimezone()
        self.desk=Desk(self.root,self)
    def session(self):
        mode=self.modes[self.index]
        ui='JOG' if mode=='A' else ('ROUTE' if self.ui=='MIXED' else self.ui)
        session=Session(self.task,mode,ui,self.key,self.index+1,task_started=self.task_started,**self.kwargs)
        session.trace.extra.update(depth_enabled=self.allow_depth and ui!='JOG',
                                   fixed_speed_x=self.fixed_speed or 'NA')
        return session

if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--task',choices=[*TITLES,"all","hard_pair","final_20"],default='fill_egg_holder')
    parser.add_argument('--route',action='store_true')
    parser.add_argument('--trial',action='store_true')
    parser.add_argument('--mode',choices=['A','PD','FF','CTC','NDO','FOUR','FIVE'],default='FIVE')
    parser.add_argument('--no-depth',action='store_true')
    locks=parser.add_mutually_exclusive_group()
    locks.add_argument('--lock-1x',dest='fixed_speed',action='store_const',const=1)
    locks.add_argument('--lock-3x',dest='fixed_speed',action='store_const',const=3)
    args=parser.parse_args()
    root=tk.Tk()
    routes=['PD','FF','CTC','NDO']
    modes={'FIVE':['A',*routes],'FOUR':routes}.get(args.mode,[args.mode])
    ui='MIXED' if args.mode=='FIVE' else 'ROUTE' if args.route or args.mode=='FOUR' else 'LIVE'
    batch=Batch(root,ui,args.task,modes,allow_depth=not args.no_depth,fixed_speed=args.fixed_speed)
    root.mainloop()
