"""Independent physics worker. Retarget the next unsampled reference, in SI units."""
import time
import threading
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from spatial import motion
from scenarios import GATE_RISE_S, Scenario
from route import optimize


class Curve:
    def __init__(self,state,goal,T):
        p,v,a=state
        self.T=T
        self.goal=goal.copy()
        h=goal-p
        b=v*T
        c=a*T*T/2
        self.coeff=np.array([p,b,c,10*h-6*b-3*c,-15*h+8*b+3*c,6*h-3*b-c])

    def at(self,t):
        u=min(t/self.T,1.)
        a,b,c,d,e,f=self.coeff
        return (a+u*(b+u*(c+u*(d+u*(e+u*f)))),
                (b+u*(2*c+u*(3*d+u*(4*e+u*5*f))))/self.T,
                (2*c+u*(6*d+u*(12*e+u*20*f)))/self.T**2)


class Live:
    def __init__(self,m,mode='CTC',logging=False,task='carry',*,
                 gate_rise_s=GATE_RISE_S,realtime_factor=1.):
        if not np.isfinite(realtime_factor) or not .01<=realtime_factor<=1:
            raise ValueError('realtime_factor must be between 0.01 and 1')
        self.realtime_factor=realtime_factor
        self.gate_rise_s=gate_rise_s
        self.task=task
        self.m=m
        self.d=mj.MjData(m)
        self.dt=m.opt.timestep
        self.lock=threading.RLock()
        self.stop=threading.Event()
        self.mode=mode
        self.file=None
        if logging:
            Path('results').mkdir(exist_ok=True)
            self.file=open(f'results/live_{time.time_ns()}.jsonl','w',buffering=1)
        self.reset()

    def log(self,event,**values):
        if self.file:
            self.file.write(json.dumps(dict(event=event,mode=self.mode,wall=time.perf_counter()-self.origin,
                sim=self.d.time,tcp=self.d.site('tcp').xpos.tolist(),cube=self.d.body('cube').xpos.tolist(),
                closed=self.closed,task=self.task,disturbed=self.scenario.active,
                estimated_nm=self.scenario.estimate.tolist(),**values))+'\n')

    def reset(self):
        with self.lock:
            mj.mj_resetDataKeyframe(self.m,self.d,0)
            mj.mj_forward(self.m,self.d)
            self.curve=None
            self.plan=[]
            self.tail=[]
            self.done=0
            self.dwelling=False
            self.demo=[]
            self.paused=self.closed=self.hit=False
            self.error=''
            self.steps=self.edits=0
            self.origin=time.perf_counter()
            self.hold=self.d.site('tcp').xpos.copy()
            self.started=False
            self.pending=False
            self.samples=0
            self.stable=0
            self.route_sse=self.load_sse=0.
            self.route_n=self.load_n=0
            self.was_forced=False
            self.gate_start=None
            self.scenario=Scenario(self.task,gate_rise_s=self.gate_rise_s)
            self.stream=motion(self.m,self.d,None,references=self.references(),mode=self.mode,scenario=self.scenario)
            timing=(dict(gate_rise_s=self.gate_rise_s,realtime_factor=self.realtime_factor)
                    if self.task=='dynamic' else {})
            self.log('reset',**timing)

    def reference(self):
        if self.curve is not None:
            return self.curve.at(self.index*self.dt)
        return self.hold.copy(),np.zeros(3),np.zeros(3)

    def references(self):
        while True:
            yield (*self.reference(),0 if self.closed else 255)

    def install(self,curve):
        self.curve=curve
        self.index=0
        self.count=round(curve.T/self.dt)

    def submit(self,points):
        """Commit the complete revision only after the new suffix solves."""
        with self.lock:
            if self.error:
                raise ValueError('Reset after a fault.')
            if self.curve and not self.plan:
                raise ValueError('Reset before switching to a route.')
            editing=bool(self.plan)
            if editing and self.curve is None:
                raise ValueError('Route finished. Reset for a new run.')
            freeze=self.curve is not None and (self.dwelling or (self.count-self.index)*self.dt<.25)
            first=self.done+int(freeze and not self.dwelling)
            if points[:first]!=self.plan[:first] or len(points)<=first:
                raise ValueError(f'Rows 1 to {first} locked. Keep them unchanged.')
            if points==self.plan:
                return
            if freeze:
                state=self.curve.at(self.curve.T)
                remaining=None
            else:
                state=self.reference()
                remaining=None
                if editing:
                    remaining=(self.count-self.index)*self.dt
                    if points[first].seconds!=self.plan[first].seconds:
                        raise ValueError('Keep current segment duration unchanged.')
            pieces=optimize(state,points[first:],self.dt,remaining)
            validate=getattr(self,'validate_route',None)
            if validate is not None:validate(pieces,freeze)
            if not freeze:
                self.install(pieces.pop(0))
            self.tail=pieces
            self.plan=points.copy()
            self.started=self.pending=True
            self.edits+=int(editing)
            self.steps+=1
            self.log('revision' if editing else 'route',first=first+1,points=[vars(p) for p in points],
                     gate_delay_wall=None if self.gate_start is None else time.perf_counter()-self.gate_start,
                     gate_delay_sim=None if self.gate_start is None else self.d.time-self.scenario.onset)

    def next_piece(self):
        self.hold=self.curve.goal.copy()
        if not self.dwelling:
            p=self.plan[self.done]
            self.done+=1
            self.log('reached',row=self.done)
            if p.action=='flyclose':
                self.closed=True
                self.log('grip',moving=True)
            if p.action in ('close','open'):
                self.closed=p.action=='close'
                self.dwelling=True
                self.install(Curve((self.hold,np.zeros(3),np.zeros(3)),self.hold,.7))
                self.log('grip')
                return
        self.dwelling=False
        if self.tail:
            self.install(self.tail.pop(0))
        else:
            self.curve=None
            self.log('route_end')

    def target(self,goal,T,manual=True):
        with self.lock:
            if self.error:
                raise ValueError('Reset after a simulation fault.')
            state=self.reference()
            if not .2<=T<=8 or np.linalg.norm(goal-state[0])/T>.5:
                raise ValueError('Use 0.2 to 8 seconds and average speed below 500 mm/s.')
            if manual:
                self.demo=[]
            editing=self.curve is not None and self.index<self.count
            self.edits+=int(editing)
            self.index=0
            self.count=round(T/self.dt)
            self.curve=Curve(state,goal,self.count*self.dt)
            self.steps+=1
            self.paused=False
            self.started=True
            self.pending=True
            self.log('redirect' if editing else 'move',xyz=goal.tolist(),duration=T,manual=manual)

    def grip(self,closed):
        with self.lock:
            if self.error:
                raise ValueError('Reset after a simulation fault.')
            self.demo=[]
            self.closed=closed
            self.started=True
            self.log('grip')

    def advance_demo(self):
        item=self.demo.pop(0)
        self.closed=item['grip']=='close'
        self.target(np.array(item['xyz']),item['seconds'],False)

    def step(self):
        if self.paused or not self.started or self.error:
            return
        try:
            p,self.hit=next(self.stream)
            if self.task=='dynamic':
                scene=self.scenario
                scene.observe_gate(self.m,self.d)
                if scene.onset is not None and self.gate_start is None:
                    self.gate_start=time.perf_counter()
                    self.log('gate_onset',onset_s=scene.onset,rise_m=scene.rise)
                if scene.gate_hit or (self.hit and self.curve is not None):
                    self.log('gate_result',gate_collision=bool(scene.gate_hit),min_cube_gap_mm=1000*scene.clearance if np.isfinite(scene.clearance) else None)
                if scene.gate_hit:
                    self.hit=True
                    raise ValueError('Moving gate collision. Reset.')
            self.stable=self.stable+1 if self.scenario.success(self.d) else 0
            if self.plan and self.curve:
                aligned=self.curve.at((self.index+1)*self.dt)[0]
                sq=float(np.sum((aligned-self.d.site('tcp').xpos)**2))*1e6
                self.route_sse+=sq
                self.route_n+=1
                if self.scenario.active:
                    self.load_sse+=sq
                    self.load_n+=1
                if self.scenario.active!=self.was_forced:
                    self.was_forced=self.scenario.active
                    self.log('force_on' if self.was_forced else 'force_off')
                if self.index+1==self.count and not self.tail and (self.dwelling or self.plan[-1].action not in ('open','close')):
                    self.log('route_metrics',rmse_mm=(self.route_sse/self.route_n)**.5,
                             load_rmse_mm=(self.load_sse/self.load_n)**.5 if self.load_n else None,
                             load_samples=self.load_n,samples=self.route_n)
            self.samples+=1
            if self.pending or self.samples%25==0:
                self.log('applied' if self.pending else 'sample',ref=p.tolist())
                self.pending=False
            if self.hit:
                raise ValueError('Barrier collision. Reset.')
            if self.curve is None:
                return
            self.index+=1
            left=self.count-self.index
            # Redirect in flight on approach and both overhead turns.
            if self.plan:
                if left==0:
                    self.next_piece()
                    if self.task=='dynamic' and self.curve is None:
                        self.log('gate_result',gate_collision=False,min_cube_gap_mm=1000*self.scenario.clearance if np.isfinite(self.scenario.clearance) else None)
            elif self.demo and (left==0 or (left==100 and len(self.demo) in (7,4,3))):
                self.advance_demo()
            elif left==0:
                self.hold=self.curve.goal
                self.curve=None
                self.log('hold')
        except (ValueError,np.linalg.LinAlgError) as exc:
            self.error=str(exc)
            self.log('fault',message=self.error)
            self.curve=None
            self.demo=[]

    def run(self):
        deadline=time.perf_counter()
        while not self.stop.is_set():
            with self.lock:
                self.step()
            # Pace wall time only. All controller and trajectory steps still use model dt.
            deadline+=self.dt/self.realtime_factor
            now=time.perf_counter()
            if deadline<now-.02:
                deadline=now
            self.stop.wait(max(0,deadline-now))
