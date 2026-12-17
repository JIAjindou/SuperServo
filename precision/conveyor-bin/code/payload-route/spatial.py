"""3D waypoint -> quintic TCP path -> differential IK -> CTC."""
import argparse
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from cameras import scene,observe,OUT,unproject,VIEWS
from compare import controllers
from observer import NDO

def segment(start,end,T,t):
    u=t/T
    delta=end-start
    return (start+delta*u**3*(10-15*u+6*u*u),
            delta*30*u*u*(1-u)**2/T,
            delta*60*u*(1-u)*(1-2*u)/T**2)

def planned(start,points,dt):
    if not 1<=len(points)<=64:
        raise ValueError('Expected 1 to 64 waypoints')
    for item in points:
        if 'pixel' in item:
            name,u,v=item['pixel']
            cal=json.loads((OUT/'observation.json').read_text())['views'][name]
            end=unproject(cal,np.load(OUT/(name+'.npy')),u,v)+item.get('offset',[0,0,0])
        else:
            end=np.asarray(item['xyz'],float)
        T=float(item['seconds'])
        if end.shape!=(3,) or not np.isfinite(end).all() or not .1<=T<=10:
            raise ValueError(item)
        grip={'open':255,'close':0}[item['grip']]
        n=round(T/dt)
        for k in range(n):
            yield (*segment(start,end,n*dt,k*dt),grip)
        start=end


def motion(m,d,points,record=False,references=None,mode='CTC',scenario=None):
    observer=NDO(m.opt.timestep,d.qvel[:7]) if mode=='NDO' else None
    ik=mj.MjData(m)
    ik.qpos[:]=d.qpos
    mj.mj_forward(m,ik)
    site=ik.site('tcp')
    R=site.xmat.reshape(3,3).copy()
    start=site.xpos.copy()
    dt=m.opt.timestep
    jac=np.zeros((6,m.nv))
    dj=np.zeros_like(jac)
    mass=np.empty((m.nv,m.nv))
    J=jac[:,:7]
    frames=[]
    rows=[]
    hit=False
    peak=0
    source=references if references is not None else planned(start,points,dt)
    for p,v,a,grip in source:
        for _ in range(3):
            mj.mj_forward(m,ik)
            mj.mj_jacSite(m,ik,jac[:3],jac[3:],site.id)
            rot=.5*np.cross(site.xmat.reshape(3,3).T,R.T).sum(axis=0)
            if np.linalg.norm(p-site.xpos)<1e-7 and np.linalg.norm(rot)<1e-7:
                break
            ik.qpos[:7]+=np.linalg.pinv(J)@np.r_[p-site.xpos,rot]
        mj.mj_forward(m,ik)
        q=ik.qpos[:7]
        if np.linalg.norm(site.xpos-p)>1e-4 or np.any(q<m.jnt_range[:7,0]) or np.any(q>m.jnt_range[:7,1]):
            raise ValueError(f'IK infeasible near {p}')
        mj.mj_jacSite(m,ik,jac[:3],jac[3:],site.id)
        inv=np.linalg.pinv(J)
        dq=inv@np.r_[v,0,0,0]
        ik.qvel[:7]=dq
        mj.mj_forward(m,ik)
        mj.mj_jacDot(m,ik,dj[:3],dj[3:],site.xpos,m.body('hand').id)
        ddq=inv@(np.r_[a,0,0,0]-dj[:,:7]@dq)
        if mode in ('CTC','NDO'):
            mj.mj_fullM(m,d,mass)
            d.ctrl[:7]=mass[:7,:7]@(ddq+1600*(q-d.qpos[:7])+80*(dq-d.qvel[:7]))+m.dof_damping[:7]*d.qvel[:7]
            if observer:
                d.ctrl[:7]-=observer.estimate
                tau_cmd=np.clip(d.ctrl[:7],*m.actuator_forcerange[:7].T)
        else:
            d.ctrl[:7]=q
            if mode=='FF':
                m.actuator_biasprm[:7,0]=-m.actuator_biasprm[:7,2]*dq
        d.ctrl[7]=grip
        d.qfrc_applied[:7]=d.qfrc_bias[:7]
        if scenario:
            scenario.apply(m,d)
        if record:
            frames.append(d.qpos.copy())
            rows.append(np.r_[d.time,p,v,a,q,dq,ddq,d.site('tcp').xpos])
        mj.mj_step(m,d)
        if observer:
            net=tau_cmd-m.dof_damping[:7]*d.qvel[:7]
            observer.update(mass[:7,:7],d.qvel[:7],net)
            if scenario:
                scenario.estimate=observer.estimate.copy()
        mj.mj_forward(m,d)
        hit |= m.geom('wall').id in d.contact.geom
        peak=max(peak,d.body('cube').xpos[2])
        yield p,hit

    return frames,rows,hit,peak

def execute(m,d,points):
    stream=motion(m,d,points,True)
    try:
        while True:
            next(stream)
    except StopIteration as done:
        frames,rows,hit,peak=done.value
    names=['time']+[f'{s}_{i}' for s in ('p','v','a','q','dq','ddq','actual') for i in ('xyz' if s in ('p','v','a','actual') else '1234567')]
    np.savetxt(OUT/'trajectory.csv',rows,header=','.join(names),comments='',delimiter=',',fmt='%.9g')
    print('wall',hit,'peak',peak,'final',d.body('cube').xpos,'error mm',1000*np.linalg.norm(d.body('cube').xpos-[.49,.2,.205]))
    return frames

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--plan',default='waypoints.json')
    parser.add_argument('--observe',action='store_true')
    parser.add_argument('--view',action='store_true')
    args=parser.parse_args()
    m=controllers(scene())['CTC']
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,0)
    mj.mj_forward(m,d)
    observe(m,d)
    if not args.observe:
        frames=execute(m,d,json.loads(Path(args.plan).read_text(encoding='utf-8-sig')))
        if args.view:
            from cameras import replay
            replay(m,d,frames)
