"""SuperServo trial recorder. Passive observer, never returns state to a planner."""
import csv, json, time, hashlib, difflib
from pathlib import Path
import numpy as np
import mujoco as mj
import imageio_ffmpeg as ff

NA='NA'
def table(path,columns,rows):
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore',restval=NA)
        w.writeheader()
        w.writerows(rows)

def raw(x):
    if isinstance(x,np.generic):return x.item()
    if isinstance(x,np.ndarray):return x.tolist()
    raise TypeError(type(x))

def changed(a,b):
    sm=difflib.SequenceMatcher(None,a,b,autojunk=False)
    return sum(max(j-i,l-k) for tag,i,j,k,l in sm.get_opcodes() if tag!='equal')

class Trial:
    def __init__(self,folder,m,d,**config):
        self.folder=Path(folder)
        self.folder.mkdir(exist_ok=True,parents=True)
        self.m,self.d=m,d
        if abs(m.opt.timestep*config.get('substeps',1)-.002)>1e-10:raise ValueError('Expected 500 Hz controller')
        self.config=dict(model=NA,task=NA,controller=NA,observation=NA,speed=NA,method='ROUTE',
                         model_trace='external')
        self.config.update(config)
        self.config['dt_s']=.002
        self.config['physics_dt_s']=m.opt.timestep
        self.config['initial_qpos_sha256']=hashlib.sha256(d.qpos.tobytes()).hexdigest()
        (self.folder/'config.json').write_text(json.dumps(self.config,default=raw,indent=2))
        self.events=(self.folder/'events.jsonl').open('x',buffering=1)
        self.fp=(self.folder/'trajectory.csv').open('x',newline='')
        self.writer=csv.writer(self.fp)
        self.writer.writerow(['timestamp_ns','wall_s','sim_s','attempt']+
            [f'{src}_{var}_{axis}' for src in ['desired','actual'] for var in ['p_m','v_m_s','a_m_s2'] for axis in 'xyz']+
            [f'{mode}_{j}' for mode in ['q','dq','ddq'] for j in range(18)]+['grip_command'])
        self.attempt=1
        self.plan=[]
        self.calls=[]
        self.planning_start=None
        self.records=[]
        self.active=None
        self.execution=0.
        self.samples=0
        self.frames=[d.qpos.copy()]
        self.last_grip=255
        self.contacts=False
        self.fingers={m.body(name).id for name in ('Lleft_finger','Lright_finger')}
        self.object_id=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'gpu')
        if self.object_id<0:self.object_id=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'Twin')
        self.belt_ids={m.body(n).id for n in ('Hex','Twin')} if config.get('task')=='conveyor' else set()
        self.start=time.monotonic()
        self.end=None
        self.j=np.zeros((3,m.nv))
        self.dj=np.zeros_like(self.j)
        self.site=m.site('L').id
        self.body=m.site_bodyid[self.site]
        self.log('start')

    def stamp(self):
        return dict(timestamp_ns=time.time_ns(),wall_s=time.monotonic()-self.start,sim_s=self.d.time,attempt=self.attempt)
    def log(self,event,**kw):
        e=dict(event=event,**self.stamp(),**kw)
        e['sim']=e['sim_s'];e['wall']=e['wall_s']
        self.events.write(json.dumps(e,default=raw)+'\n')
        self.records.append(e)
        return e
    def run(self):
        if self.active is None:self.active=self.log('execution_start')['wall_s']
    def stop(self):
        if self.active is not None:
            self.execution+=self.log('execution_stop')['wall_s']-self.active
            self.active=None
        self.fp.flush()
    def submit(self,points,online=False,retry=False):
        points=list(points)
        n=changed(self.plan,points) if online else NA
        self.log('submission',kind='online' if online else 'retry' if retry else 'initial' if not self.plan else 'continuation',
                 point_count=len(points),modified_points=n,points=[vars(p) for p in points])
        self.plan=points
    def fail(self,why):
        self.stop()
        self.log('attempt_end',success=False,reason=why)
        self.report(False)
    def retry(self):
        self.attempt+=1
        self.log('retry')
    def begin_planning(self):
        self.planning_start=self.log('planning_start')['wall_s']
    def end_planning(self):
        if self.planning_start is None:raise ValueError('No planning start')
        seconds=time.monotonic()-self.start-self.planning_start
        self.log('initial_plan' if not self.plan else 'revision_plan',seconds=seconds)
        self.planning_start=None
    def infer(self,request,images,purpose):
        """request(images) performs one actual API call and returns (reply, usage dict)."""
        key=self.call_start(len(images),purpose)
        try:
            reply,usage=request(images)
        except BaseException:
            self.call_end(key,status='error')
            raise
        fields=('input_tokens','output_tokens','cost_usd')
        self.call_end(key,**{k:v for k,v in (usage or {}).items() if k in fields and v is not None})
        return reply
    def call_start(self,images=NA,purpose=NA):
        key=len(self.calls)+1
        e=self.log('model_start',call_id=key,images=images,purpose=purpose)
        self.calls.append(dict(call_id=key,images=images,purpose=purpose,attempt=self.attempt,
            start_ns=e['timestamp_ns'],start_wall_s=e['wall_s'],start_sim_s=e['sim_s']))
        return key
    def call_end(self,key,input_tokens=NA,output_tokens=NA,cost_usd=NA,status='ok'):
        c=self.calls[key-1]
        if 'end_ns' in c:raise ValueError('Duplicate model end')
        e=self.log('model_end',call_id=key,input_tokens=input_tokens,output_tokens=output_tokens,cost_usd=cost_usd,status=status)
        c.update(end_ns=e['timestamp_ns'],end_wall_s=e['wall_s'],end_sim_s=e['sim_s'],
                 seconds=e['wall_s']-c['start_wall_s'],input_tokens=input_tokens,
                 output_tokens=output_tokens,cost_usd=cost_usd,status=status)
    def before(self,p,v,a,grip):
        self.run()
        d=self.d
        if grip!=self.last_grip:
            self.log('grip_command',kind='close' if grip==0 else 'open')
            self.last_grip=grip
        # For evaluation only. A contact change is not a proof of a stable grasp.
        if self.object_id>=0:
            fingers=set()
            paired={j:set() for j in self.belt_ids}
            for c in d.contact:
                left,right=self.m.geom_bodyid[c.geom]
                if left==self.object_id:fingers.add(right)
                if right==self.object_id:fingers.add(left)
                if left in paired:paired[left].add(right)
                if right in paired:paired[right].add(left)
            touching=any(self.fingers<=ids for ids in paired.values()) if paired else self.fingers<=fingers
            if self.contacts!=touching:
                self.log('bilateral_contact',kind='begin' if touching else 'end')
                self.contacts=touching
        stamp=self.stamp()
        pos=d.site_xpos[self.site]
        mj.mj_jacSite(self.m,d,self.j,None,self.site)
        mj.mj_jacDot(self.m,d,self.dj,None,pos,self.body)
        self.row=(*stamp.values(),*p,*v,*a,*pos,*(self.j@d.qvel))
        self.vel=d.qvel.copy()
        self.q=d.qpos[:18].copy()
        self.grip=grip
    def after(self,acc=None):
        # mj_step leaves the acceleration used to integrate the pre-step state.
        self.samples+=1
        if self.samples%20==0:self.frames.append(self.d.qpos.copy())
        if acc is None:acc=self.d.qacc
        self.writer.writerow((*self.row,*(self.j@acc+self.dj@self.vel),*self.q,*self.vel[:18],*acc[:18],self.grip))
    def report(self,success=NA):
        self.fp.flush()
        rows=self.records
        by=lambda name:[e for e in rows if e['event']==name]
        plans=by('submission')
        edits=[e for e in plans if e['kind']=='online']
        full=self.config['model_trace']=='complete'
        def total(field):
            vals=[c.get(field,NA) for c in self.calls]
            return sum(vals) if full and all(isinstance(v,(int,float)) for v in vals) else NA
        stop=self.end or self.stamp()
        info=dict(success=success,attempts=self.attempt,failed_attempts=sum(e['success']==False for e in by('attempt_end')),
            task_wall_s=stop['wall_s'],task_sim_s=stop['sim_s'],execution_wall_s=self.execution,
            execution_sim_s=self.d.time,model_calls=len(self.calls) if full else NA,
            path_submissions=len(plans),retry_submissions=sum(e['kind']=='retry' for e in plans),rejected_submissions=len(by('rejected')),online_edits=len(edits),
            online_replans=sum(c['purpose']=='online_replan' for c in self.calls) if full and
            all(c['purpose']!=NA for c in self.calls) else NA,
            modified_points=sum(e['modified_points'] for e in edits),
            initial_points=plans[0]['point_count'] if plans else NA,
            first_submission_wall_s=plans[0]['wall_s'] if plans else NA,
            first_planning_s=next((e['seconds'] for e in by('initial_plan')),NA),
            inference_s=total('seconds'),images=total('images'),input_tokens=total('input_tokens'),
            output_tokens=total('output_tokens'),cost_usd=total('cost_usd'))
        table(self.folder/'attempts.csv','attempt wall_s sim_s success reason'.split(),by('attempt_end'))
        table(self.folder/'summary.csv',list(info),[info])
        table(self.folder/'calls.csv','call_id attempt purpose start_ns end_ns start_wall_s end_wall_s start_sim_s end_sim_s seconds images input_tokens output_tokens cost_usd status'.split(),self.calls)
        table(self.folder/'events.csv','timestamp_ns wall_s sim_s attempt event kind point_count modified_points success reason'.split(),rows)
        return info
    def finish(self,success=NA):
        self.stop()
        if not self.records or self.records[-1]['event']!='attempt_end':
            if not any(e['event']=='attempt_end' and e['attempt']==self.attempt for e in self.records):
                self.log('attempt_end',success=success)
        self.end=self.log('end',success=success)
        result=self.report(success)
        self.fp.close()
        self.events.close()
        import sys,subprocess
        if self.samples%20:self.frames.append(self.d.qpos.copy())
        np.save(self.folder/'positions.npy',self.frames)
        mj.mj_saveModel(self.m,str(self.folder/'scene.mjb'),None)
        if self.config.get('defer_hd'):
            return result
        self.render_video()
        return result

    def render_video(self,background=False):
        import sys,subprocess
        with (self.folder/'video.log').open('w') as f:
            python=Path(__file__).resolve().parent/".venv/bin/python" if ".app/Contents/MacOS/" in sys.executable else sys.executable
            cmd=[str(python),str(Path(__file__).resolve()),str(self.folder.resolve())]
            if background:
                if sys.platform=='darwin':cmd=['/usr/sbin/taskpolicy','-b',*cmd]
                return subprocess.Popen(cmd,stdout=f,stderr=f,start_new_session=True,stdin=subprocess.DEVNULL)
            subprocess.run(cmd,check=True,stdout=f,stderr=f)

class ScreenVideo:
    """Record exactly the rendered sensor views on a wall-time timeline."""
    def __init__(self,trial):
        self.t=trial
        self.last=None
        self.n=0
        self.hd=trial.config.get('hd_views',False)
        self.size=(1920,1440) if self.hd else (1792,576) if trial.config.get('wrist_rgb') else (1152,576)
        self.enc=ff.write_frames(str(trial.folder/'full.mp4'),self.size,fps=25,codec='libx264',
                                 output_params=['-preset','ultrafast','-threads','1','-movflags','+faststart'])
        self.enc.send(None)
    def advance(self,wall):
        while self.last is not None and self.n<round(wall*25):
            self.enc.send(self.last)
            self.n+=1
    def draw(self,images):
        from PIL import Image
        canvas=Image.new('RGB',self.size)
        tiles=[(960,0),(0,0),(0,720),(960,720)] if self.hd else [(0,0),(768,0),(768,288),(1152,48)]
        for im,xy in zip(images,tiles):canvas.paste(im,xy)
        e=self.t.log('frame')
        data=canvas.tobytes()
        if self.last is None:self.last=data
        self.advance(e['wall_s'])
        self.last=data
    def close(self):
        self.advance(self.t.end['wall_s'])
        if self.last is not None:self.enc.send(self.last)
        self.enc.close()

def render_replay(folder):
    """Separate process so offscreen rendering never changes the control GL context."""
    folder=Path(folder)
    m=mj.MjModel.from_binary_path(str(folder/'scene.mjb'))
    d=mj.MjData(m)
    metal=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'Twin')>=0
    if metal or mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'gpu')>=0:
        from studio_live import Studio
        from PIL import Image
        studio=Studio(m)
        size=(1440,720) if metal else (1152,576)
        include_wrist=studio.wrist_id>=0
        if include_wrist:size=(1920,720)
        enc=ff.write_frames(str(folder/'execution.mp4'),size,fps=25,codec='libx264',
                            output_params=['-threads','2','-movflags','+faststart'])
        enc.send(None)
        try:
            canvas=Image.new('RGB',size)
            w,h=size
            for q in np.load(folder/'positions.npy'):
                d.qpos[:]=q
                mj.mj_forward(m,d)
                if include_wrist:
                    overview,top,side,wrist=studio.render(d)
                    canvas.paste(overview.resize((960,720)),(0,0))
                    canvas.paste(wrist.resize((960,720)),(960,0))
                else:
                    for img,xy in zip(studio.render(d),[(0,0),(2*w//3,0),(2*w//3,h//2)]):canvas.paste(img,xy)
                enc.send(canvas.tobytes())
        finally:
            enc.close()
            studio.ctx.release()
        return
    cam=mj.MjvCamera()
    mj.mjv_defaultCamera(cam)
    cam.lookat[:]=[.42,-.04,.16]
    cam.azimuth=115
    cam.elevation=-34
    cam.distance=1.04
    w,h=min(m.vis.global_.offwidth,768)//16*16,min(m.vis.global_.offheight,576)//16*16
    enc=ff.write_frames(str(folder/'execution.mp4'),(w,h),fps=25,codec='libx264',
                        output_params=['-threads','2','-movflags','+faststart'])
    enc.send(None)
    try:
        with mj.Renderer(m,h,w,max_geom=2000) as renderer:
            for q in np.load(folder/'positions.npy'):
                d.qpos[:]=q
                mj.mj_forward(m,d)
                renderer.update_scene(d,camera=cam)
                enc.send(renderer.render().tobytes())
    finally:enc.close()

if __name__=='__main__':
    import sys
    # Limit offscreen GPU contexts and encoder memory across batch jobs on macOS.
    if sys.platform == 'darwin':
        import fcntl
        with Path(__file__).open('rb') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX)
            render_replay(sys.argv[1])
    else:
        render_replay(sys.argv[1])

def verify_pair(left,right):
    """Reject unverified comparisons before aggregating metrics."""
    configs=[json.loads((Path(folder)/'config.json').read_text()) for folder in (left,right)]
    for cfg in configs:
        if cfg.get('task')=='GPU PCIe x16' and cfg.get('fixture_audit')!='pass':
            raise ValueError('GPU fixture not validated for insertion')
    for key in ('model','task','controller','observation','speed','dt_s','layout','initial_qpos_sha256',
                'initial_limit_s','correction_limit_s'):
        if key not in configs[0] and key not in configs[1]:continue
        a,b=[c.get(key,NA) for c in configs]
        if a in (None,NA,'') or a!=b:raise ValueError('Unmatched or unknown '+key)
    return True
