"""Minimum integrated squared Cartesian jerk with fixed passage times."""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class Point:
    xyz: tuple
    seconds: float
    action: str

    @property
    def pos(self):
        return np.array(self.xyz)/1000


@dataclass(frozen=True)
class JointPoint(Point):
    grip: float  # normalized actuator target, 0 closed to 1 open

    def __post_init__(self):
        if not 0 <= self.grip <= 1 or self.action not in ('pass','stop'):
            raise ValueError('Joint route requires grip 0 to 1 and optional pass or stop')


def format_point(p):
    fields=[*p.xyz,p.seconds]
    if isinstance(p,JointPoint):
        fields.append(p.grip)
    fields.append(p.action)
    return ' '.join(map(str,fields))


def parse(text,minimum=2,*,joint=False):
    points=[]
    for line in text.splitlines():
        cols=line.replace(',',' ').split()
        if not cols:
            continue
        if joint and len(cols) not in (5,6):
            raise ValueError('Use X Y Z seconds grip [pass/stop]')
        if not joint and len(cols) not in (4,5):
            raise ValueError('Use X Y Z seconds [pass/close/open/stop]')
        x,y,z,t=map(float,cols[:4])
        if not np.isfinite([x,y,z,t]).all() or not .2<=t<=10:
            raise ValueError('Finite XYZ, segment time 0.2 to 10 s required')
        if joint:
            action=cols[5].lower() if len(cols)==6 else 'pass'
            points.append(JointPoint((x,y,z),t,action,float(cols[4])))
            continue
        action=cols[4].lower() if len(cols)==5 else 'pass'
        if action not in ('pass','close','open','stop'):
            raise ValueError('Unknown action: '+action)
        points.append(Point((x,y,z),t,action))
    if not minimum<=len(points)<=64:
        raise ValueError('Submit the full plan (2 to 64 rows).')
    return points


def coeff(left,right,T):
    p,v,a=left
    b=v*T
    c=a*T*T/2
    h=right[0]-p-b-c
    r=right[1]*T-b-2*c
    s=right[2]*T*T-2*c
    return np.array([p,b,c,10*h-4*r+.5*s,-15*h+7*r-s,6*h-3*r+.5*s])


class Piece:
    def __init__(self,left,right,T):
        self.c=coeff(left,right,T)
        self.T=T
        self.goal=right[0].copy()
        self.grip=None

    def at(self,t):
        u=t/self.T
        a,b,c,d,e,f=self.c
        return (a+u*(b+u*(c+u*(d+u*(e+u*f)))),
                (b+u*(2*c+u*(3*d+u*(4*e+u*5*f))))/self.T,
                (2*c+u*(6*d+u*(12*e+u*20*f)))/self.T**2)


def plan_grip(pieces,points,state):
    """Quintic opening on the same rounded clock as XYZ. No added dwell."""
    for piece,p in zip(pieces,points,strict=True):
        end=np.array([p.grip,0.,0.])
        curve=Piece(state,end,piece.T)
        # Only a mid-segment replan can start with nonzero derivatives.
        # Reject overshoot rather than clipping the spliced trajectory.
        if state[1] or state[2]:
            roots=np.polynomial.polynomial.polyroots(curve.c[1:]*np.arange(1,6))
            for u in roots:
                if abs(u.imag)<1e-8 and 0<u.real<1:
                    if not -1e-9<=curve.at(u.real*curve.T)[0]<=1+1e-9:
                        raise ValueError('Grip edit would exceed 0 to 1. Edit a later row.')
        piece.grip=curve
        state=end


def optimize(state,points,dt,remaining=None):
    n=len(points)
    times=np.array([round(p.seconds/dt)*dt for p in points])
    if remaining is not None:
        times[0]=remaining
    nodes=np.zeros((3*(n+1),3))
    nodes[:3]=state
    nodes[3::3]=[p.pos for p in points]
    free=[3*i+j for i,p in enumerate(points[:-1],1) if p.action=='pass' for j in (1,2)]
    # Three Gauss samples integrate the square of each quadratic jerk exactly.
    u=np.array([.5-np.sqrt(.15),.5,.5+np.sqrt(.15)])
    weights=np.sqrt(np.array([5,8,5])/18)
    D=np.column_stack([6+0*u,24*u,60*u*u])*weights[:,None]
    A=np.zeros((3*n,len(nodes)))
    eye=np.eye(6)
    for i,T in enumerate(times):
        A[3*i:3*i+3,3*i:3*i+6]=D@coeff(eye[:3],eye[3:],T)[3:]/T**2.5
    if free:
        nodes[free]=np.linalg.lstsq(A[:,free],-A@nodes,rcond=None)[0]
    pieces=[]
    for i,T in enumerate(times):
        piece=Piece(nodes[3*i:3*i+3],nodes[3*i+3:3*i+6],T)
        grid=np.linspace(0,1,41)[:,None]
        v=grid**np.arange(5)@(piece.c[1:]*np.arange(1,6)[:,None])/T
        if np.linalg.norm(v,axis=1).max()>4.0:
            raise ValueError('Path exceeds 4.0 m/s. Increase time or reduce edit.')
        pieces.append(piece)
    return pieces
