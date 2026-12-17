"""Clock, X5 physics and event accounting for the upstream Tk console."""
import csv,json,threading,time,secrets,ctypes,subprocess,queue,shutil
from pathlib import Path
from datetime import datetime
from challenges import TITLES
import numpy as np
from control import Bench,ROOT,MOTION_SPEED
from x5_live import Live
from telemetry import Trace
from route import parse
from dataclasses import replace

class Session:
    def __init__(self,task,mode,ui,batch,trial,limit=180,folder=ROOT/'Results',task_started=None):
        self.b=b=Bench(mode,task)
        b.motion_speed=MOTION_SPEED
        self.interface='JOG' if mode=='A' else ui
        self.used_speeds=set()
        self.nominal=[[],[]]
        self.jog=None
        self.batch=batch
        self.trial=trial
        self.limit=limit
        self.lock=threading.RLock()
        self.arms=[Live(self,i) for i in range(2)]
        self.started=self.reason=None
        self.paused=False
        self.error=''
        self.running=0
        self.task_started=task_started or datetime.now().astimezone()
        self.trial_started=None
        self.root=Path(folder)
        self.folder=self.root/TITLES[task]/f'{self.task_started:%Y-%m-%d_%H-%M-%S}_{TITLES[task]}_{batch.split("_")[-1]}'

        self.folder.mkdir(exist_ok=True,parents=True)
        self.path=self.folder/f'{trial:02}_{mode}_{secrets.token_hex(4)}.jsonl'
        self.trace=Trace(b,self.path)
        self.trace.extra=dict(depth_queries=0,motion_speed_x=MOTION_SPEED,task_started_at=self.task_started.isoformat(timespec='seconds'),interface=self.interface,upstream='4fc0dbd',batch=batch,trial=trial,
            still_resolution='960x720',moving_resolution='960x720',translation_speed_m_s='NA',
            first_route_submit_wall_s='NA',initial_waypoints='NA',online_edits=0,changed_points=0,route_submissions=0,
            new_routes=0,route_revisions=0,left_initial_waypoints='NA',right_initial_waypoints='NA',
            controller_wall_s='NA',execution_sim_s=0.)
        self.log(['start'])

    def log(self,cmd):
        b=self.b
        with self.path.open('a') as f:
            print(json.dumps(dict(b.state(),motion_speed_x=b.motion_speed,batch=self.batch,trial=self.trial,wall=time.time(),command=cmd,
                score=b.t.score,peak=b.peak,interface=self.interface,reason=self.reason)),file=f)

    def command(self,i,cmd,value=None,source=None,speed=None):
        with self.lock:
            if self.reason:raise ValueError('Trial ended')
            now=time.monotonic()
            if self.started is None:
                self.started=now
                self.trial_started=datetime.now().astimezone().isoformat(timespec='milliseconds')
                self.log(['timer_start'])
            if now-self.started>=self.limit:raise ValueError('Time out')
            t=self.trace
            l=self.arms[i]
            t.submit(i,cmd,value,now)
            n=0
            edit=False
            path=False
            previous_speed=self.b.motion_speed
            scaled=False
            try:
                if self.interface=='JOG':
                    if self.jog is not None:raise ValueError('Wait for READY')
                    if cmd not in ('ready','home','wait','open','close','left','right','forward','back','up','down'):
                        raise ValueError('Use direction buttons only')
                    scaled=cmd in ('left','right','forward','back','up','down')
                    if scaled and speed is not None:
                        if not .25<=speed<=5:raise ValueError('Speed must be 0.25 to 5')
                        self.b.motion_speed=speed
                    plan=self.b.plan_action(i,cmd,value)
                    self.jog=(i,cmd,plan,1)
                    path=cmd not in ('open','close','wait')
                    if cmd in ('ready','home','open','close'):l.log('grip_command',command=cmd)
                elif cmd in ('pause','resume'):
                    self.paused=cmd=='pause'
                    l.log(cmd)
                elif cmd in ('home','ready'):
                    l.begin_joint(cmd=='ready')
                    l.log('grip_command',command=cmd)
                elif not l.ready or l.joint:raise ValueError('Select L or R and wait for Ready')
                elif cmd in ('route','patch'):
                    if self.interface!='ROUTE':raise ValueError('Route disabled')
                    raw,speed=value
                    if not .25<=speed<=5:raise ValueError('Speed must be 0.25 to 5')
                    nominal=parse(raw)
                    points=[replace(p,seconds=p.seconds/speed) for p in nominal]
                    if l.curve is not None:
                        # Only retime future segments. Preserve the active segment's deadline.
                        keep=l.done+int(not l.dwelling)
                        for j in range(min(keep,len(points))):
                            if nominal[j].seconds!=self.nominal[i][j].seconds:
                                raise ValueError('Keep started segment durations unchanged.')
                            points[j]=replace(points[j],seconds=l.plan[j].seconds)
                    if l.curve is None:
                        if cmd=='patch':raise ValueError('Plan finished. Submit a new plan.')
                        if points==l.plan:raise ValueError('Plan completed. Enter new points.')
                        l.plan=[];l.done=0
                    edit=bool(l.plan)
                    changed=sum(x!=y for x,y in zip(l.plan,points))+abs(len(l.plan)-len(points))
                    l.submit(points)
                    self.nominal[i]=nominal
                    self.b.motion_speed=speed
                    scaled=True
                    path=True
                    n=len(points)
                    t.extra['route_submissions']+=1
                    t.extra['route_revisions' if edit else 'new_routes']+=1
                    first_key=('left','right')[i]+'_initial_waypoints'
                    if t.extra[first_key]=='NA':t.extra[first_key]=n
                    if t.extra['initial_waypoints']=='NA':
                        t.extra['initial_waypoints']=n
                        t.extra['first_route_submit_wall_s']=now-self.started
                    if edit:t.extra['changed_points']+=changed
                elif cmd in ('open','close'):
                    l.grip(cmd=='close')
                    l.log('grip_command',command=cmd)
                elif cmd=='target':
                    if self.interface=='ROUTE':raise ValueError('Use Run / Update')
                    edit=l.curve is not None
                    l.target(np.array(value[:3])/1000,value[3])
                    self.paused=False
                    path=True
                    n=1
                    if edit:t.extra['changed_points']+=1
                else:raise ValueError(cmd)
            except (ValueError,np.linalg.LinAlgError,ZeroDivisionError) as e:
                self.b.motion_speed=previous_speed
                t.end('rejected',str(e))
                raise ValueError(str(e)) from e
            if scaled:
                self.used_speeds.add(self.b.motion_speed)
                t.extra['motion_speed_x']=self.b.motion_speed if len(self.used_speeds)==1 else 'mixed'
                t.event('motion_speed',arm='LR'[i],motion_speed_x=self.b.motion_speed)
            t.extra['online_edits']+=int(edit)
            t.accepted+=1
            self.b.actions+=1
            t.paths+=int(path)
            if cmd not in ('pause','resume'):
                t.updates+=1
                t.event('trajectory_update',arm='LR'[i],command=cmd,source=source or cmd,path_submission=path,online_edit=edit,points=n)
            t.event('accepted')
            t.pending=False
            self.log([i,cmd,value])

    def step(self):
        b=self.b
        if self.jog is not None:
            i,cmd,plan,j=self.jog
            path,vel,acc,goal,p=plan
            if j<len(path):b.step(path[j],vel[j],acc[j])
            else:b.step(goal,np.zeros(16),np.zeros(16))
            self.running+=1
            if j==len(path)-1+140:
                b.q=goal
                if p is not None or cmd=='home':b.goals[i]=p
                self.arms[i].ready=b.goals[i] is not None
                if cmd in ('ready','home','open','close'):
                    self.arms[i].closed=cmd=='close'
                self.jog=None
            else:self.jog=(i,cmd,plan,j+1)
            return
        if self.interface=='JOG':
            # Hold both completed JOG targets while idle. ROUTE state is independent.
            b.step(b.q,np.zeros(16),np.zeros(16))
            return
        q=b.q.copy()
        v=np.zeros(16);a=np.zeros(16)
        moving=self.jog is not None or any(l.joint or l.curve for l in self.arms)
        for l in self.arms:l.sample(q,v,a)
        b.step(q,v,a)
        b.q=q
        self.running+=int(moving)

    def run(self):
        clock=time.monotonic()
        try:
            while True:
                with self.lock:
                    if self.reason:return
                    now=time.monotonic()
                    if self.started and now-self.started>=self.limit:
                        self.reason='timeout';break
                    if self.started and not self.paused:
                        moving=self.jog is not None or any(l.joint or l.curve for l in self.arms)
                        self.step()
                        if moving:self.trace.execution+=min(.02,max(0,now-getattr(self,'last',now)))
                        if self.b.t.score==100:
                            self.reason='success';break
                    self.last=now
                clock+=.002
                delay=clock-time.monotonic()
                if delay>0:time.sleep(delay)
                elif delay<-.02:clock=time.monotonic()
        except Exception as e:
            self.error=str(e)
            self.reason='interrupted'
        self.end=time.monotonic()

    def finish(self,video):
        t=self.trace
        b=self.b
        duration=min(self.limit,getattr(self,'end',time.monotonic())-self.started) if self.started else 0
        timestamps=dict(task_started_at=t.extra['task_started_at'],trial_started_at=self.trial_started or 'NA',
                        trial_ended_at=datetime.now().astimezone().isoformat(timespec='milliseconds'))
        t.extra.update(**timestamps,controller_wall_s=duration,execution_sim_s=self.running*.002)
        t.partial=int(self.jog is not None)+sum(int(bool(l.joint or l.curve)) for l in self.arms)
        row=t.finish(self.reason,b.t.score,duration)
        self.log(['finish'])
        row.update(**timestamps,motion_speed_x=t.extra['motion_speed_x'],method='Skydive JOG' if b.mode=='A' else {'FF':'PD + FF','NDO':'CTC + NDO'}.get(b.mode,b.mode),task=b.task,mode=b.mode,interface=self.interface,trial=self.trial,
            score=b.t.score,peak=b.peak,success=int(self.reason=='success'),reason=self.reason,
            seconds=b.elapsed*.002,wall_seconds=duration,log=self.path.name,video=self.path.with_suffix('.mp4').name,
            video_ok=int(video),error=self.error)
        with (self.folder/'summary.csv').open('a',newline='') as f:
            w=csv.DictWriter(f,list(row))
            if not f.tell():w.writeheader()
            w.writerow(row)

        # A separate cross-task index uses paths relative to the index itself.
        index=self.root/'Batch Summaries'
        index.mkdir(exist_ok=True)
        with (index/(self.batch+'_summary.csv')).open('a',newline='') as f:
            w=csv.DictWriter(f,list(row))
            if not f.tell():w.writeheader()
            prefix=Path('..')/self.folder.relative_to(self.root)
            w.writerow(dict(row,log=str(prefix/row['log']),video=str(prefix/row['video'])))

class Movie:
    """Record the Tk NSView, including its controls, without reading other windows."""
    def __init__(self,root,path):
        self.root=root
        self.fn=ctypes.CDLL(str(ROOT.parent/'work/tk_capture.dylib')).capture
        self.h=round(root.winfo_height()*960/root.winfo_width())*2
        self.proc=subprocess.Popen([shutil.which('ffmpeg') or '/opt/homebrew/bin/ffmpeg','-loglevel','error','-n',
            '-f','rawvideo','-pix_fmt','rgba','-s',f'1920x{self.h}','-framerate','15','-i','pipe:0',
            '-an','-c:v','libx264','-threads','3','-preset','veryfast','-crf','16','-pix_fmt','yuv420p',
            '-movflags','+frag_keyframe+empty_moov+default_base_moof',str(path.with_suffix('.mp4'))],stdin=subprocess.PIPE)
        self.q=queue.Queue(4)
        self.bad=False
        self.origin=time.monotonic()
        self.thread=threading.Thread(target=self.encode)
        self.thread.start()

    def snap(self,last=False):
        if self.bad or (self.q.full() and not last):return
        buf=ctypes.create_string_buffer(1920*self.h*4)
        if not self.fn(self.root.title().encode(),buf,1920,self.h):
            self.bad=True
            return
        # Cocoa can return an empty backing layer before the first window paint.
        if not np.frombuffer(buf,dtype=np.uint8)[::4096].any():
            if last:self.bad=True
            return
        item=(round((time.monotonic()-self.origin)*15),buf,last)
        while self.thread.is_alive():
            try:self.q.put(item,timeout=.1);return
            except queue.Full:pass

    def encode(self):
        n=0;prev=None
        try:
            while True:
                item=self.q.get()
                if item is None:break
                k,buf,end=item
                while n<k:
                    self.proc.stdin.write(prev or buf)
                    n+=1
                if k>=n or end:
                    for _ in range(30 if end else 1):
                        self.proc.stdin.write(buf);n+=1
                prev=buf
                if end:break
        except Exception:self.bad=True
        finally:
            self.proc.stdin.close()
            if self.proc.wait():self.bad=True

    def close(self):
        self.snap(True)
        if self.bad and self.thread.is_alive():self.q.put(None)
        self.thread.join()
        return not self.bad
