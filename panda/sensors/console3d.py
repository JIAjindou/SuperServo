import vision,servo
"""Local desktop waypoint console. No model service or browser required."""
import tkinter as tk
import json
import time
import sys
from pathlib import Path
import numpy as np
import mujoco as mj
from cameras import VIEWS,W,H,models_for,unproject,landmarks,gate_height
from live import Live
from scenarios import GATE_RISE_S
from route import format_point, parse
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
    def __init__(self,root,mode='CTC',trial=False,task='carry',route=False,*,
                 gate_rise_s=GATE_RISE_S,realtime_factor=1.,joint=False):
        self.joint=joint
        route=route or joint
        self.route=route
        self.r=root
        assert trial and joint and mode=='NDO'
        root.title('PANDA   /   Spatial Control     •     MuJoCo simulation')
        if route:root.title('PANDA / JOINT ROUTE   |   RGB-D + encoders')
        root.configure(bg=BG)
        self.models=models_for(task)
        self.m=self.models[mode]
        self.d=mj.MjData(self.m)
        self.renderer=mj.Renderer(self.m,H,W)
        self.photos={}
        self.maps={}
        self.canvases={}
        self.cal=vision.calibration()
        self.m.site('tcp').rgba[3]=0
        self.live=Live(copy.copy(self.m),mode,task=task,
                       gate_rise_s=gate_rise_s,realtime_factor=realtime_factor)
        self.quick=False
        self.trial=trial
        self.fields=[]
        root.bind('<Escape>',lambda _:self.pause())
        root.protocol('WM_DELETE_WINDOW',self.close)
        head=self.row(root)
        self.label(head,'PANDA   /   JOINT ROUTE' if joint else
                   'PANDA   /   ROUTE' if route else 'PANDA   /   LIVE RETARGET',17,MINT)
        self.title=self.label(head,'',12)
        self.status=self.label(head,'READY',13,GOLD)
        self.status.pack_configure(side='right')
        self.modes={}
        self.tasks={}
        if not trial:
            bar=self.row(root)
            self.label(bar,'Controller',11,DIM)
            for key,title in [('PD','PD'),('FF','PD + FF'),('CTC','CTC'),('NDO','CTC + NDO')]:
                self.modes[key]=self.button(bar,title,lambda k=key:self.switch(k))
            self.label(bar,'Task',11,DIM)
            for key,title in [('carry','Carry'),('precision','Precision'),('payload','Payload'),('dynamic','Dynamic')]:
                self.tasks[key]=self.button(bar,title,lambda k=key:self.switch_task(k))
        views=self.row(root)
        self.width=min(480,(root.winfo_screenwidth()-85)//3,max(320,(root.winfo_screenheight()-(470 if route else 390))*4//3))
        self.height=self.width*3//4
        for name in VIEWS:
            c=tk.Canvas(views,width=self.width,height=self.height,highlightthickness=0,bg=PANEL)
            c.pack(side='left',padx=3)
            c.bind('<Button-1>',lambda e,n=name:self.pick(n,e))
            self.canvases[name]=c
        line=self.row(root)
        self.tcp=self.label(line,'',12,MINT)
        self.grip=self.label(line,'',12)
        self.info=self.label(line,'',12,GOLD)
        if route:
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
            if not trial:self.button(controls,'Run demo',self.example)
            fast=self.row(root)
            self.quick_label=self.label(fast,'Inspect',11,MINT)
            self.button(fast,'Live / Inspect',self.toggle)
            self.button(fast,'Lift 435',lambda:self.vertical(435))
            self.button(fast,'Grasp Z 205',lambda:self.vertical(205))
            self.button(fast,'Place Z 208',lambda:self.vertical(208))
            self.label(fast,'Live keeps other target axes. Enter = Retarget',10,DIM)
            root.bind('<Return>',lambda _:self.move())
        self.log=self.label(self.row(root),'',11,INK)
        if not route:self.label(self.row(root),'Quintic  |  500 Hz simulation  |  Retarget while moving. Grip acts immediately. No automatic avoidance.',10,DIM)
        self.reset()
        self.worker=threading.Thread(target=self.live.run,daemon=True)
        self.worker.start()
        root.after(20,self.tick)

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
        if not self.trial:self.button(bar,'Example',self.load_route)
        timing=self.row(side)
        self.label(timing,'Speed ×',10,DIM)
        self.speed=tk.Entry(timing,width=5,font=('Courier',11),bg=PANEL,fg=INK,insertbackground=MINT)
        self.speed.pack(side='left')
        self.speed.insert(0,'1')
        self.route_base=[]
        self.label(timing,'Patch   #   X   Y   Z   seconds   grip   [pass / stop]' if self.joint
                   else 'Patch:   #   X   Y   Z   seconds   action',10,DIM)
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

    def load_route(self):
        self.editor.delete('1.0','end')
        if self.live.task=='dynamic':
            self.editor.insert('1.0',vision.dynamic_route(self.features))

    def commit_route(self,points):
        rate=float(self.speed.get())
        if not .25<=rate<=10:
            raise ValueError('Use speed 0.25 to 10')
        scaled=[replace(p,seconds=p.seconds/rate) for p in points]
        if min(p.seconds for p in scaled)<.04:
            raise ValueError('Each movement needs at least 40 ms')
        self.live.submit(scaled)
        self.route_base=points
        self.speed.config(state='readonly',readonlybackground=BG)
        dt=self.live.dt
        return sum(round(p.seconds/dt)*dt+.7*(p.action in ('open','close')) for p in scaled)

    def patch_row(self,event=None):
        try:
            no,line=self.patch.get().strip().split(maxsplit=1)
            n=int(no)
            original=list(self.route_base)
            if not 1<=n<=len(original):
                raise ValueError('Choose an existing row number.')
            original[n-1]=parse(line,minimum=1,joint=self.joint)[0]
            self.commit_route(original)
            self.editor.delete('1.0','end')
            self.editor.insert('1.0','\n'.join(map(format_point,original)))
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
            points=parse(raw,joint=self.joint)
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

    def switch(self,mode):
        if self.trial or mode==self.live.mode:return
        with self.live.lock:
            self.live.m=copy.copy(self.models[mode])
            self.live.mode=mode
            self.reset()

    def switch_task(self,task):
        if self.trial or task==self.live.task:return
        with self.live.lock:
            self.models=models_for(task)
            self.renderer.close()
            self.m=self.models[self.live.mode]
            self.d=mj.MjData(self.m)
            self.renderer=mj.Renderer(self.m,H,W)
            self.live.m=copy.copy(self.m)
            self.live.d=mj.MjData(self.live.m)
            self.live.task=task
            self.reset()

    def reset(self):
        self.live.reset()
        self.auto_gate=False
        self.detected=False
        self.title.config(text={'carry':'Carry over barrier','precision':'Seat in socket | 1 mm gap',
                                'dynamic':'Moving gate','payload':'Off-centre load | side force'}[self.live.task])
        for key,button in self.tasks.items():
            active=key==self.live.task
            button.config(bg=MINT if active else PANEL,fg=BG if active else INK)
        for key,button in self.modes.items():
            active=key==self.live.mode
            button.config(bg=MINT if active else PANEL,fg=BG if active else INK)
        if self.route:
            self.speed.config(state='normal')
            self.route_base=[]
            self.patch.delete(0,'end')
            self.snapshot()
            self.draw()
            if self.live.task=='dynamic':self.load_route()
            self.log.config(text='X Y Z (mm)   seconds   grip   [pass / stop]     |     0 closed  -  1 open     |     Shared clock, no automatic hold'
                            if self.joint else 'Full plan: X Y Z (mm) seconds [pass / close / open / stop]. Submit with Ctrl+Enter or Cmd+Enter.')
            return
        self.quick=True
        self.quick_label.config(text='LIVE')
        self.snapshot()
        self.status.config(text='READY')
        self.log.config(text='LIVE: click TOP for XY or SIDE for height. Each click moves immediately.')
        self.set_fields(self.xyz(),1.2)
        self.draw()

    def toggle(self):
        self.quick=not self.quick
        self.quick_label.config(text='LIVE' if self.quick else 'Inspect')

    def target_mm(self):
        with self.live.lock:
            l=self.live
            return (l.curve.goal if l.curve else l.hold)*1000

    def vertical(self,z):
        xyz=self.target_mm()
        xyz[2]=z
        self.set_fields(xyz)
        self.move(xyz)

    def xyz(self):
        return servo.tcp(servo.enc(self.d)[0])*1000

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
        u=min(W-1,int(event.x*W/self.width))
        v=min(H-1,int(event.y*H/self.height))
        if self.quick and name=='side':
            # Match the displayed ruler, independent of background depth.
            self.vertical(height_at_row(self.cal[name],self.target_mm()[:2],v))
            return
        self.renderer.update_scene(self.d,camera=name)
        self.renderer.enable_depth_rendering()
        depth=self.renderer.render()
        point=unproject(self.cal[name],depth,u,v)*1000
        if self.quick and name=='top':
            point[2]=self.target_mm()[2]
            self.set_fields(point)
            self.move(point)
            return
        if not self.route:self.set_fields(point)
        self.log.config(text='Surface from %s  [%d, %d]    •    XYZ mm:  %.1f   %.1f   %.1f    •    Edit Z for clearance before moving.'%(name,u,v,*point))

    def preview(self):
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
                for z in (205,260,320,375,435,500,565):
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
            r=self.renderer
            r.update_scene(d,camera=name)
            r.disable_depth_rendering()
            rgb=r.render()
            if self.route and name=='top' and (not self.d.time or self.live.task=='dynamic'):
                r.enable_depth_rendering()
                depth=r.render()
                f=vision.features(rgb,depth,self.cal[name])
                if not self.d.time:
                    self.first_rgb,self.first_depth=rgb.copy(),depth.copy()
                    self.features=f
                    self.initial=f"Initial RGB-D (mm)    Cube top: {vision.text(f['cube'])}    |    Green region: {vision.text(f['pad'])}"
                if self.live.task=='dynamic':
                    z=None if f['gate'] is None else f['gate'][2]
                    self.landmark.config(text=self.initial+'    |    Blue gate Z: '+(f'{z} mm' if z is not None else 'not visible'))
                else:
                    height=f"{f['wall'][2]} mm" if f['wall'] is not None else 'not visible'
                    self.landmark.config(text=self.initial+'    |    RGB-D barrier top: '+height)
            small=rgb[np.arange(self.height)[:,None]*H//self.height,np.arange(self.width)*W//self.width]
            data=f'P6\n{self.width} {self.height}\n255\n'.encode()+small.tobytes()
            self.photos[name]=tk.PhotoImage(data=data,format='PPM')
            c.delete('all')
            c.create_image(0,0,image=self.photos[name],anchor='nw')
            c.create_rectangle(5,5,84,29,fill=BG,outline='')
            c.create_text(44,17,text=name.upper(),fill=INK,font=('Helvetica',10,'bold'))
        self.preview()
        self.tcp.config(text='TCP mm    X %.1f     Y %.1f     Z %.1f'%tuple(self.xyz()))
        self.grip.config(text='Jaw encoder  %.1f mm'%(sum(servo.enc(d)[0][7:])*1000))
        self.info.config(text='Step %d    %.2f s'%(self.steps,d.time))

    def move(self,point=None):
        try:
            xyz,T=self.read()
            if point is not None:xyz=point
            self.live.target(xyz/1000,T)
            self.log.config(text='New target    %.1f   %.1f   %.1f mm   |   %.2f s'%(*xyz,T))
        except ValueError as e:
            self.log.config(text=str(e))

    def hand(self,closed):
        try:
            self.live.grip(closed=='close')
        except ValueError as e:
            self.log.config(text=str(e))

    def example(self):
        self.reset()
        with self.live.lock:
            self.live.demo=json.loads((ROOT/'waypoints.json').read_text())
            self.live.advance_demo()
        self.log.config(text='Demo: 3 in-flight redirects. Retarget takes over at any time.')

    def pause(self):
        with self.live.lock:
            self.live.paused=True

    def resume(self):
        with self.live.lock:
            self.live.paused=False

    def snapshot(self):
        l=self.live
        with l.lock:
            self.d.qpos[:]=l.d.qpos
            self.d.qvel[:]=l.d.qvel
            self.d.time=l.d.time
            self.d.mocap_pos[:]=l.d.mocap_pos
            self.steps=l.steps
            self.active=l.curve is not None

            curve=l.curve
            t=l.index*l.dt if self.active else 0
            state='STOPPED' if l.error else 'PAUSED' if l.paused else 'MOVING' if self.active else 'READY'
            label=f'{state}   /   {l.edits} edits'
            if self.active:
                label+=f'   {curve.T-t:.1f}s left'
            if self.route:
                tail=list(l.tail)
                self.markers=[(i+1,p.pos*1000) for i,p in enumerate(l.plan) if i>=l.done]
                locked=l.done+int(self.active and not l.dwelling and (l.count-l.index)*l.dt<.25)
                progress=f'{l.done}/{len(l.plan)} reached    |    {l.edits} edits'
                if self.joint:
                    progress+=f'    |    Grip target {l.grip_reference()[0]:.2f}'
                if self.active:
                    progress+=f'    |    Row {l.done+1}' if not l.dwelling else '    |    Grip hold'
                    progress+=f'    |    {(curve.T-t):.2f} s'
                label=state+'   '+str(l.done)+' / '+str(len(l.plan))
            error=l.error
        if self.route:
            self.progress.config(text=progress)
            self.editor.tag_remove('locked','1.0','end')
            self.editor.tag_remove('active','1.0','end')
            self.editor.tag_add('locked','1.0',f'{locked+1}.0')
            if self.active and locked==l.done and self.markers:
                self.editor.tag_add('active',f'{locked+1}.0',f'{locked+2}.0')
        self.status.config(text=label)
        if error:self.log.config(text='Trial ended')
        self.path=[curve.at(u)[0]*1000 for u in np.linspace(t,curve.T,24)] if curve else []
        if self.route:
            for piece in tail:
                self.path.extend(piece.at(u)[0]*1000 for u in np.linspace(0,piece.T,10)[1:])
        mj.mj_forward(self.m,self.d)

    def tick(self):
        old=(self.d.time,self.steps,self.active)
        self.snapshot()
        if old!=(self.d.time,self.steps,self.active):
            self.draw()
            if old[2] and not self.active:
                print(self.status['text'],self.info['text'],flush=True)
        self.r.after(30,self.tick)

    def close(self):
        self.live.stop.set()
        self.worker.join()
        self.renderer.close()
        self.r.destroy()
