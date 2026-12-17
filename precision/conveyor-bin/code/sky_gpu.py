"""Local ROUTE console: RGB-D user input only. No route examples or hidden object state."""
import sys,time,json,threading,tkinter as tk
from pathlib import Path
from PIL import ImageTk
import numpy as np,mujoco as mj
from pc_contact import load,root
import arm,reach
from servo_log import Trial,ScreenVideo,NA
from compare import controllers

sys.path.append(str(Path('superservo/original').resolve()))
if Path(sys.path[0]).name=='payload-route':
    from live import Live
    from route import parse
    from observer import NDO
else:
    from superservo.original.live import Live
    from superservo.original.route import parse
    from superservo.original.observer import NDO

class GPU(Live):
    def __init__(self,i,*,model_factory=load,output=root,task='GPU PCIe x16',**metadata):
        self.m=m=model_factory(i)
        self.d=d=mj.MjData(m)
        self.dt=m.opt.timestep*metadata.get("substeps",1)
        self.lock=threading.RLock()
        self.closed=self.dwelling=self.started=self.paused=False
        self.error=''
        self.plan=[];self.tail=[]
        self.steps=self.edits=self.done=0
        self.curve=self.gate_start=None
        self.folder=output/str(time.time_ns())
        self.folder.mkdir(parents=True)
        self.frames=[]
        (self.folder/'layout.txt').write_text(str(i))
        for j in range(2):
            d.qpos[j*9:j*9+9]=[0,-np.pi/4,0,-3*np.pi/4,0,np.pi/2,(-1)**j*np.pi/4,.04,.04]
            sl=slice(j*8,j*8+7)
            m.actuator_gainprm[sl,0]=1
            m.actuator_biasprm[sl,:3]=0
            m.actuator_ctrllimited[sl]=False
        mj.mj_forward(m,d)
        self.hold=d.site('L').xpos.copy()
        self.local=controllers(reach.scene())['CTC']
        self.data=mj.MjData(self.local)
        base=m.body('Llink0').pos
        self.stream=arm.motion(self.local,self.data,None,references=((p-base,v,a,g) for p,v,a,g in self.references()))
        self.obs=NDO(self.dt,d.qvel[:7])
        self.mass=np.empty((self.local.nv,self.local.nv))
        self.record()
        self.failed=False
        self.trial=Trial(self.folder,m,d,task=task,controller='CTC + NDO',
                         observation='front 768x576 + TOP RGB-D 384x288 + side 384x288 + wrist RGB 640x480' if metadata.get('wrist_rgb') else 'studio:768x576 + TOP RGB-D 384x288 + side 384x288',
                         speed='ROUTE seconds x1, max 0.30 m/s, 1.5 m/s^2',layout=i,**metadata)
    def log(self,event,**kw):
        if event=='grip':kw['kind']='close' if self.closed else 'open'
        self.trial.log(event,**kw)
        if event=='route_end':self.trial.stop()
    def fail(self,reason):
        if self.failed:return
        self.trial.fail(reason)
        self.save()
        self.resume_velocity=np.zeros((3,self.m.nv))
        mj.mj_jacSite(self.m,self.d,self.resume_velocity,None,self.m.site('L').id)
        self.resume_velocity=self.resume_velocity@self.d.qvel
        self.failed=True
        self.curve=None
        self.tail=[]
        self.dwelling=False
        self.paused=False
        self.error=''
        self.hold=self.d.site('L').xpos.copy()
        # A generator that raised an IK exception cannot be resumed.
        # Re-seed IK from the measured joints, preserving NDO and gripper state.
        self.data.qpos[:]=self.d.qpos[:9]
        self.data.qvel[:]=self.d.qvel[:9]
        base=self.m.body('Llink0').pos
        self.stream=arm.motion(self.local,self.data,None,references=((p-base,v,a,g) for p,v,a,g in self.references()))
    def reference(self):
        if self.failed and self.curve is None:
            return self.hold.copy(),self.resume_velocity.copy(),np.zeros(3)
        return super().reference()
    def validate_route(self,pieces,freeze):
        # Screen the actual quintics, including edited suffixes, before commit.
        for piece in pieces:
            u=np.linspace(0,1,round(piece.T/self.dt)+1)[:,None]
            for order,limit in [(1,.30),(2,1.5)]:
                c=np.polynomial.polynomial.polyder(piece.c,m=order)/piece.T**order
                if np.max(np.linalg.norm((u**np.arange(len(c)))@c,axis=1))>limit+1e-9:
                    raise ValueError('Motion limit exceeded. Increase duration.')
        seed=mj.MjData(self.local)
        seed.qpos[:]=self.d.qpos[:9]
        base=self.m.body('Llink0').pos
        def samples():
            for piece in pieces:
                for t in np.linspace(0,piece.T,1+int(np.ceil(piece.T/.02))):
                    p,v,a=piece.at(t)
                    yield p-base,v,a,255
        for _ in arm.motion(self.local,seed,None,references=samples()):pass
    def submit(self,points):
        try:return self._submit(points)
        except ValueError as exc:
            self.log('rejected',reason=str(exc))
            raise
    def _submit(self,points):
        retry=self.failed
        online=self.curve is not None
        prior=self.plan
        done=self.done
        if not online and prior:
            if not retry and points[:len(prior)]==prior:points=points[len(prior):]
            if not points:raise ValueError("Enter new waypoints")
            self.plan=[];self.done=0
        if sum(p.seconds for p in points)>14:
            self.plan,self.done=prior,done
            raise ValueError('14 seconds motion limit')
        prev=self.steps
        if retry:self.trial.retry()
        try:super().submit(points)
        except Exception:
            self.plan,self.done=prior,done
            if retry:
                self.trial.log('attempt_end',success=False,reason='rejected_retry')
                self.trial.report(False)
            raise
        if self.steps==prev:
            self.log('unchanged')
            return
        if retry:self.failed=False
        self.trial.submit(points,online,retry)
        if prior and not online:self.log('continued',closed=self.closed)
        if not self.paused:self.trial.run()
    def plan_from_model(self,request):
        """Only fixed live camera frames. No user-supplied overlays or eval fields."""
        if not hasattr(self,'_studio'):
            from studio_live import Studio
            self._studio=Studio(self.m)
        images=tuple(frame.copy() for frame in self._studio.render(self.d))
        purpose='retry' if self.failed else 'online_replan' if self.curve else 'continuation' if self.plan else 'initial'
        self.trial.begin_planning()
        try:
            text=self.trial.infer(request,images,purpose)
            try:points=parse(text,minimum=1 if self.plan else 2,allow_fly=hasattr(self,'running_belt'))
            except ValueError as exc:
                self.log('rejected',reason=str(exc))
                raise
        finally:self.trial.end_planning()
        self.submit(points)
    def finish(self,result=NA):
        self.trial.stop()
        self.save()
        if self.failed:result=False
        elif result != NA:self.log('attempt_end',success=result)
        return self.trial.finish(result)
    def record(self):
        self.frames.append(self.d.qpos.copy())
    def step(self):
        try:self._advance()
        except (ValueError,StopIteration) as exc:
            self.log('fault',message=str(exc))
            self.fail('IK fault')
            raise
    def _advance(self):
        m,d,h=self.m,self.d,self.data
        h.qpos[:]=d.qpos[:9];h.qvel[:]=d.qvel[:9]
        mj.mj_forward(self.local,h)
        next(self.stream)
        d.ctrl[:8]=h.ctrl
        d.qfrc_applied[:9]=h.qfrc_applied
        d.qfrc_applied[9:16]=d.qfrc_bias[9:16]
        d.ctrl[15]=255
        mj.mj_fullM(self.local,h,self.mass)
        d.ctrl[:7]-=self.obs.estimate
        tau_cmd=np.clip(d.ctrl[:7],*m.actuator_forcerange[:7].T)
        self.trial.before(*self.reference(),0 if self.closed else 255)
        if hasattr(self,'micro'):
            self.trial.after(self.micro.step(m,d))
        else:
            mj.mj_step(m,d)
            self.trial.after()
        self.obs.update(self.mass[:7,:7],d.qvel[:7],tau_cmd-self.local.dof_damping[:7]*d.qvel[:7])
        mj.mj_forward(m,d)
        moving=self.curve is not None
        if moving:
            self.index+=1
            if self.index>=self.count:self.next_piece()
        if round(d.time/self.dt)%20==0:self.record()
        if moving and self.curve is None:
            self.save()
            self.trial.report()
    def save(self):
        np.save(self.folder/'motion.npy',self.frames)
def main(i):
    if i is None:
        from pc_contact import scene,exact
        i=time.time_ns()
        mj.mj_saveModel(scene(exact),str(root/f'{i}.mjb'),None)
    from studio_live import Studio
    g=GPU(i,defer_hd=True,preview=True)
    studio=Studio(g.m,preview=True)
    g._studio=studio
    window(g,studio,'PANDA / ROUTE GPU')

def window(g,studio,title):
    video=ScreenVideo(g.trial)
    top=tk.Tk();top.title(title)
    top.lift();top.focus_force();top.after(600,lambda:top.attributes('-topmost',False));top.attributes('-topmost',True)

    bg='#0c1118'
    top.configure(bg=bg)
    top.resizable(False,False)
    def bar():
        frame=tk.Frame(top,bg=bg)
        frame.pack(fill='x',padx=12,pady=6)
        return frame
    def caption(parent,text='',color='#a8b9c9',side='left'):
        a=tk.Label(parent,text=text,font=('Menlo',12),fg=color,bg=bg,bd=0)
        a.pack(side=side)
        return a
    header=bar()
    caption(header,'PANDA   /   ROUTE     ', '#f1f6fa')
    caption(header,'CTC + NDO','#66dfc6')
    status=caption(header,side='right')
    panel=tk.Frame(top,bg=bg)
    panel.pack(padx=10)
    views=[]
    for j in range(3):
        a=tk.Label(panel,bd=0,highlightthickness=0,padx=0,pady=0)
        a.grid(row=int(j==2),column=int(j>0),rowspan=1 if j else 2,padx=(4 if j else 0,0),
               pady=(4 if j==2 else 0,0))
        views.append(a)
    info=bar()
    caption(info,'PLAN    ','#66dfc6')
    caption(info,'X Y Z seconds stop / flyclose / open / pass  ⌘ ↵' if hasattr(g,'running_belt') else 'X  Y  Z   seconds   stop / close / open / pass     ⌘ ↵')
    reading=caption(info,'TOP   /   RGB-D     ·     mm',side='right')
    def sample(event):
        u,v=event.x,event.y
        if not (0<=u<384 and 0<=v<288):return
        height,width=studio.depth_mm.shape
        u,v=int((u+.5)*width/384),int((v+.5)*height/288)
        depth=studio.depth_mm[v,u]/1000
        cam=g.d.cam_xpos[0];R=g.d.cam_xmat[0].reshape(3,3)
        f=(height/2)/np.tan(np.deg2rad(g.m.cam_fovy[0]/2))
        xyz=1000*(cam+R@np.array([(u-(width-1)/2)/f,((height-1)/2-v)/f,-1])*depth)
        reading.configure(text='TOP RGB-D   /   XYZ mm     '+'    '.join(f'{t:.2f}' for t in xyz))
        g.log('pixel',u=u,v=v,xyz=xyz.tolist())
    views[1].bind('<Button-1>',sample)
    views[1].configure(cursor='crosshair')
    edit=tk.Text(top,height=3,width=72,font=('Menlo',13),undo=True,bg='#172230',
                 fg='#edf4fa',insertbackground='#66dfc6',bd=0,highlightthickness=0,padx=12,pady=7)
    edit.pack(fill='x',padx=10)
    row=bar()
    msg=caption(row)
    def submit(*args):
        try:
            start=time.monotonic()
            try:points=parse(edit.get('1.0','end'),minimum=1 if g.plan else 2,allow_fly=hasattr(g,'running_belt'))
            except ValueError as exc:
                g.log('rejected',reason=str(exc))
                raise
            g.submit(points)
            g.log('solve',seconds=time.monotonic()-start)
            msg.configure(text='Accepted')
        except ValueError as e:
            msg.configure(text=str(e))
        return 'break'
    def toggle():
        if hasattr(g,"running_belt"):return
        if not g.curve:return
        g.paused=not g.paused;g.save();g.log('pause',paused=g.paused)
        if g.paused:g.trial.stop()
        else:g.trial.run()
        draw()
    def retry():
        if not g.started or g.failed:return
        g.fail('observed_failure')
        edit.delete('1.0','end')
        msg.configure(text='Replan')
        draw()
    def button(text,action,color):
        btn=tk.Label(row,text=text,bg=color,fg='#0c1118',font=('Helvetica',13,'bold'),
                     padx=14,pady=5,cursor='pointinghand')
        btn.pack(side='right',padx=(8,0))
        btn.bind('<Button-1>',lambda event:action())
    button('Failed / Replan',retry,'#eccaaa')
    if studio.metal or getattr(g,'auto_score',False):
        button('Finish trial',lambda:close(),'#b0dcca')
    else:
        button('Finish failed',lambda:close(False),'#eccaaa')
        button('Finish success',lambda:close(True),'#b0dcca')
    button('Run / Update',submit,'#66dfc6')
    if not hasattr(g,'running_belt'):button('Pause / Resume',toggle,'#c5d3df')
    edit.bind('<Command-Return>',submit);edit.bind('<Control-Return>',submit)
    edit.focus_set()
    def draw():
        frames=list(studio.render(g.d))
        if studio.metal and not studio.preview:
            frames=[im.resize(size) for im,size in zip(frames,[(768,576),(384,288),(384,288)])]
        video.draw(frames)
        if hasattr(g,"observe_preview"):g.observe_preview(frames,studio.depth_mm)
        for a,frame in zip(views,frames):
            a.pic=ImageTk.PhotoImage(frame)
            a.configure(image=a.pic)
        state='PAUSED' if g.paused else 'MOVING' if g.curve else 'READY'
        status.configure(text=f'{state}    {g.done}/{len(g.plan)}    TCP mm  {np.round(g.d.site("L").xpos*1000,2)}     grip width {1000*sum(g.d.qpos[7:9]):.1f} mm    {g.d.time:.2f} s')
    pending_steps=0
    def tick():
        nonlocal pending_steps
        if (g.curve or getattr(g,'running_belt',False)) and not g.paused:
            deadline=time.monotonic()+.016
            try:
                while pending_steps<30:
                    was_moving=g.curve is not None
                    g.step()
                    pending_steps+=1
                    if getattr(g,'timed_out',False):
                        msg.configure(text='Time limit')
                        break
                    if was_moving and g.curve is None:
                        edit.delete('1.0','end')
                        msg.configure(text='Plan ended')
                        break
                    # Yield to Tk without sampling extra images or skipping physics.
                    if pending_steps<30 and time.monotonic()>=deadline:
                        top.after(1,tick)
                        return
            except (ValueError,StopIteration) as e:
                edit.delete('1.0','end');msg.configure(text='Replan')
            pending_steps=0
            draw()
        top.after(15,tick)
    def close(result=NA):
        if studio.metal and g.curve and not g.paused and not getattr(g,"running_belt",False):return
        if result is True and (g.curve or not g.started or g.failed):return
        try:g.finish(result)
        finally:
            video.close()
            studio.ctx.release()
            top.destroy()
    top.protocol('WM_DELETE_WINDOW',close)
    def heartbeat():
        video.advance(time.monotonic()-g.trial.start)
        top.after(200,heartbeat)
    draw();g.log('ready');tick();heartbeat();top.mainloop()
    # Run only after wall-time capture has closed and the live GL context is gone.
    if g.trial.config.get('defer_hd') and (g.folder/'scene.mjb').exists():
        g.trial.render_video(background=True)
if __name__=='__main__':main(int(sys.argv[1]) if len(sys.argv)>1 else None)
