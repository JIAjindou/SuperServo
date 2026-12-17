from servo import enc,tcp
"""Independent physics worker. Retarget the next unsampled reference, in SI units."""
import time
import threading
import numpy as np
import mujoco as mj
from spatial import motion
from scenarios import GATE_RISE_S, Scenario
from route import JointPoint, optimize, plan_grip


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
    def __init__(self,m,mode='NDO',task='carry',*,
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
        self.reset()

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
            self.steps=self.edits=self.route_n=0
            self.hold=tcp(enc(self.d)[0])
            self.started=False
            self.scenario=Scenario(self.task,gate_rise_s=self.gate_rise_s)
            self.stream=motion(self.m,self.d,None,references=self.references(),mode=self.mode,scenario=self.scenario)

    def reference(self):
        if self.curve is not None:
            return self.curve.at(self.index*self.dt)
        return self.hold.copy(),np.zeros(3),np.zeros(3)

    @property
    def joint(self):
        return bool(self.plan) and isinstance(self.plan[0],JointPoint)

    def grip_reference(self):
        if not self.joint:
            return (0. if self.closed else 1.,0.,0.)
        if self.curve is None:
            return (self.plan[-1].grip,0.,0.)
        return self.curve.grip.at(self.index*self.dt)

    def references(self):
        while True:
            g=float(self.grip_reference()[0])
            if self.joint and (g<=.5)!=self.closed:
                # Binary compatibility for status/logs only, never a control guard.
                self.closed=g<=.5
            yield (*self.reference(),255*min(1.,max(0.,g)))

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
            if not points:
                raise ValueError('Empty route')
            joint=isinstance(points[0],JointPoint)
            if any(isinstance(p,JointPoint)!=joint for p in points):
                raise ValueError('Use a single route format for all rows.')
            if editing and joint!=self.joint:
                raise ValueError('Reset before changing route format.')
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
            if joint:
                grip=(self.curve.grip.at(self.curve.T) if freeze else self.grip_reference())
                plan_grip(pieces,points[first:],grip)
            if not freeze:
                self.install(pieces.pop(0))
            self.tail=pieces
            self.plan=points.copy()
            self.started=True
            self.edits+=int(editing)
            self.steps+=1

    def next_piece(self):
        self.hold=self.curve.goal.copy()
        if not self.dwelling:
            p=self.plan[self.done]
            self.done+=1
            if p.action in ('close','open'):
                self.closed=p.action=='close'
                self.dwelling=True
                self.install(Curve((self.hold,np.zeros(3),np.zeros(3)),self.hold,.7))
                return
        self.dwelling=False
        if self.tail:
            self.install(self.tail.pop(0))
        else:
            self.curve=None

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

    def grip(self,closed):
        with self.lock:
            if self.error:
                raise ValueError('Reset after a simulation fault.')
            self.demo=[]
            self.closed=closed
            self.started=True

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
                if scene.gate_hit:
                    self.hit=True
                    raise ValueError('Moving gate collision. Reset.')
            if self.plan and self.curve:
                self.route_n+=1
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
            elif self.demo and (left==0 or (left==100 and len(self.demo) in (7,4,3))):
                self.advance_demo()
            elif left==0:
                self.hold=self.curve.goal
                self.curve=None
        except (ValueError,np.linalg.LinAlgError) as exc:
            self.error=str(exc)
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
