"""Low-overhead per-step capture and separate offline, physics-free CSV conversion."""
from pathlib import Path
import time, json, csv, sys, subprocess, hashlib
import numpy as np
from control import ROOT,mj
DT=.002
NA='NA'
FIELDS=['q','dq','ddq','q_ref','dq_ref','ddq_ref']
DTYPE=np.dtype([('timestamp_ns','<i8'),('wall_elapsed_s','<f8'),('sim_s','<f8'),('decision_id','<i8'),('hinge_rad','<f8')]+[(f,'<f8',16) for f in FIELDS]+[('dual_mask','<u2',2)])
OBJECTS=['shell0','shell1','shell2','shell3','knob']
COST_FIELDS='model_calls inference_start_utc inference_end_utc input_images input_tokens output_tokens first_plan_s initial_model_waypoints model_replans model_changed_points model_edit_times inference_total_s api_cost_usd'.split()
def savecsv(path,rows,fields):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

class Trace:
    def __init__(self,b,path):
        self.b=b
        self.path=path
        self.folder=path.with_suffix('.data')
        self.folder.mkdir()
        assert abs(b.m.opt.timestep-DT)<1e-12
        self.raw=(self.folder/'raw.bin').open('wb')
        self.ndo=None
        if b.mode=='NDO':
            self.ndo=(self.folder/'observer.csv').open('w')
            self.ndo.write('sim_s,'+','.join(f'{a}{i}_estimate_Nm' for a in 'LR' for i in range(1,7))+'\n')
        self.events=(self.folder/'events.jsonl').open('w',buffering=1)
        self.zero=time.monotonic()
        self.start=None
        self.record=np.zeros(1,DTYPE)
        self.n=self.accepted=self.paths=self.partial=self.rejected=self.updates=0
        self.executing=None
        self.execution=0.
        self.pending=False
        self.steps=0
        self.masks=[0,0]
        self.objects=getattr(b.t,"objects",OBJECTS)
        self.objs={b.m.geom(v).id:1<<j for j,v in enumerate(self.objects)}
        self.pads={b.m.geom(arm+'pad'+pad).id:k for k,(arm,pad) in enumerate((a,p) for a in 'LR' for p in '78')}
        self.b.trace=self
        self.b.t.on_step=self.after
        self.event('initialized')
    def event(self,kind,**data):
        row=dict(event=kind,timestamp_ns=time.time_ns(),wall_elapsed_s=time.monotonic()-self.zero,
                 sim_s=self.steps*DT,decision_id=self.n,**data)
        self.events.write(json.dumps(row,ensure_ascii=False)+'\n')
    def submit(self,i,name,value,stamp):
        if self.start is None:self.start=stamp
        self.n+=1
        self.pending=True
        self.event('submitted',arm='LR'[i],command=name,value=value,submit_elapsed_s=stamp-self.zero)
    def trajectory(self,i,name,value,n,q):
        self.accepted+=1
        self.updates+=1
        if name not in ('wait','close','open'):self.paths+=1
        self.event('trajectory_update',arm='LR'[i],command=name,target=value,
                   steps=n,goal_q=q.tolist(),path_submission=name not in ('wait','close','open'))
        if name in ('close','open','home','ready'):
            self.event('grip_command',arm='LR'[i],command=name,width_m=float(q[8*i+6:8*i+8].sum()))
        self.executing=time.monotonic()
    def end(self,reason,error=None):
        if not self.pending:return
        if self.executing is None:
            self.rejected+=1
            reason='rejected' if reason!='interrupted' else reason
        else:
            self.execution+=time.monotonic()-self.executing
            if reason!='completed':self.partial+=1
        self.event(reason,error=error or NA)
        self.executing=None
        self.pending=False
        self.raw.flush()
    def before(self,q,dq,ddq):
        d=self.b.d
        r=self.record[0]
        r['timestamp_ns']=time.time_ns()
        r['wall_elapsed_s']=time.monotonic()-self.zero
        r['sim_s']=self.steps*DT
        r['decision_id']=self.n
        r['hinge_rad']=d.qpos[0] if self.b.task=='fill_egg_holder' else np.nan
        if self.ndo:
            self.ndo.write('%.6f,'%r['sim_s']+','.join('%.12g'%x for x in self.b.observer.estimate)+'\n')
        r['q']=d.qpos[-16:]
        r['dq']=d.qvel[-16:]
        r['q_ref']=q
        r['dq_ref']=dq
        r['ddq_ref']=ddq
    def after(self):
        # mj_step's qacc and contacts correspond to the state saved before integration.
        d=self.b.d
        r=self.record[0]
        r['ddq']=d.qacc[-16:]
        bits=[0,0,0,0]
        for x,y in d.contact.geom:
            if x in self.pads:bits[self.pads[x]]|=self.objs.get(y,0)
            if y in self.pads:bits[self.pads[y]]|=self.objs.get(x,0)
        for i in (0,1):
            mask=bits[2*i]&bits[2*i+1]
            if mask!=self.masks[i]:
                for k,obj in enumerate(self.objects):
                    if (mask^self.masks[i])&(1<<k):
                        self.event('dual_contact_on' if mask&(1<<k) else 'dual_contact_off',arm='LR'[i],object=obj)
                self.masks[i]=mask
            r['dual_mask'][i]=mask
        self.raw.write(self.record.tobytes())
        self.steps+=1
    def finish(self,reason,score,duration):
        if self.raw.closed:return {}
        self.end('interrupted')
        self.event('stop',reason=reason,score=score)
        self.b.trace=None
        self.b.t.on_step=None
        self.events.close()
        self.raw.close()
        if self.ndo:self.ndo.close()
        row=dict(decisions_submitted=self.n,decisions_accepted=self.accepted,decisions_rejected=self.rejected,
            partial_actions=self.partial,path_submissions=self.paths,trajectory_updates=self.updates,
            online_edits=0,execution_wall_s=self.execution,execution_sim_s=self.steps*DT,
            task_wall_s=duration,samples=self.steps)
        extra=getattr(self,'extra',{})
        for k in row.keys() & extra.keys():row[k]=extra[k]
        info=dict(**row,mode=self.b.mode,method='X5 Studio + external GUI',model=NA,task=self.b.task,contact_objects=self.objects,
            dt_s=DT,controller_hz=500,translation_speed_m_s=.19,joint_duration_scale=1.65,
            views='TOP FRONT SIDE',still_resolution='1440x960',moving_resolution='720x480',
            mujoco=mj.__version__,score=score,success=NA if reason=='interrupted' else int(score==100),
            reason=reason,source_log=self.path.name,video=self.path.with_suffix('.mp4').name,
            **dict.fromkeys(COST_FIELDS,NA))
        info.update(extra)
        if extra:
            for k in ('initial_waypoints','changed_points','route_submissions','new_routes',
                      'route_revisions','left_initial_waypoints','right_initial_waypoints'):
                if k in extra:row[k]=extra[k]
            for f in ['console3d.py','x5_session.py','route.py','x5_live.py']:
                info[f+'_sha256']=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
        for f in ['scene.xml','control.py','task.py','desktop.py','telemetry.py','challenges.py']:
            info[f+'_sha256']=hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
        (self.folder/'manifest.json').write_text(json.dumps(info,indent=2))
        savecsv(self.folder/'trial.csv',[info],list(info))
        with (self.folder/'export.log').open('w') as f:
            subprocess.Popen([sys.executable,str(Path(__file__).resolve()),str(self.folder.resolve())],
                             stdin=subprocess.DEVNULL,stdout=f,stderr=f,start_new_session=True)
        return row

def tcp(m,d,ids,q,dq,ddq,J,D):
    d.qpos[-16:]=q
    d.qvel[-16:]=dq
    mj.mj_kinematics(m,d)
    mj.mj_comPos(m,d)
    mj.mj_comVel(m,d)
    values=[]
    for link in ids:
        p=d.xpos[link]+.144*d.xmat[link,::3]
        mj.mj_jac(m,d,J,None,p,link)
        mj.mj_jacDot(m,d,D,None,p,link)
        j=J[:,-16:]
        values.extend((p,j@dq,j@ddq+D[:,-16:]@dq))
    return np.concatenate(values)

def tracking_error(folder,data,actual,desired):
    """Full trial, sample-aligned TCP position and revolute joint tracking."""
    rows=[]
    for i,arm in enumerate('LR'):
        pos=1000*np.linalg.norm(actual[:,i]-desired[:,i],axis=1)
        joints=slice(8*i,8*i+6)
        delta=data['q'][:,joints]-data['q_ref'][:,joints]
        if not (np.isfinite(pos).all() and np.isfinite(delta).all()):
            raise ValueError('Nonfinite tracking data')
        row=dict(arm=arm,samples=len(pos),tcp_rmse_mm=np.sqrt(np.mean(pos**2)),
                 tcp_mean_mm=np.mean(pos),tcp_peak_mm=np.max(pos),
                 joint_rmse_rad=np.sqrt(np.mean(delta**2)),joint_peak_rad=np.max(abs(delta)))
        for j in range(6):
            row[f'joint{j+1}_rmse_rad']=np.sqrt(np.mean(delta[:,j]**2))
        rows.append(row)
    savecsv(folder/'control_error.csv',rows,list(rows[0]))

def export(folder):
    from control import scene
    data=np.fromfile(folder/'raw.bin',dtype=DTYPE)
    meta=json.loads((folder/'manifest.json').read_text())
    if len(data)!=meta['samples']:raise ValueError('raw.bin length mismatch')
    events=[json.loads(l) for l in (folder/'events.jsonl').read_text().splitlines()]
    keys=list(dict.fromkeys(k for e in events for k in e))
    savecsv(folder/'events.csv',[{k:e.get(k,NA) for k in keys} for e in events],keys)
    m=scene(meta['task'])
    d=mj.MjData(m)
    ids=[m.body(a+'6').id for a in 'LR']
    J=np.empty((3,m.nv));D=np.empty_like(J)
    header=['timestamp_ns','wall_elapsed_s','sim_s','decision_id','hinge_rad','L_dual_mask','R_dual_mask']
    header+=[f'{a}{i}_{f}' for f in FIELDS for a in 'LR' for i in range(1,9)]
    header+=[f'{a}_tcp_{kind}_{der}_{axis}' for kind in ['actual','desired'] for a in 'LR' for der in ['pos','vel','acc'] for axis in 'xyz']
    poses=np.empty((len(data),18))
    desired=np.empty((len(data),2,3))
    with (folder/'trajectory.tmp').open('w') as out:
        out.write(','.join(header)+'\n')
        fmt='%d,%.9f,%.6f,%d,%.12g,%d,%d,'+','.join(['%.12g']*(len(header)-7))+'\n'
        for i,r in enumerate(data):
            poses[i]=tcp(m,d,ids,r['q'],r['dq'],r['ddq'],J,D)
            ref=tcp(m,d,ids,r['q_ref'],r['dq_ref'],r['ddq_ref'],J,D)
            desired[i]=ref.reshape(2,9)[:,:3]
            vals=np.concatenate([r[f] for f in FIELDS]+[poses[i],ref])
            out.write(fmt%(r['timestamp_ns'],r['wall_elapsed_s'],r['sim_s'],r['decision_id'],r['hinge_rad'],*r['dual_mask'],*vals))
    (folder/'trajectory.tmp').replace(folder/'trajectory.csv')
    if len(data):tracking_error(folder,data,poses.reshape(-1,2,9)[:,:,:3],desired)
    metrics=[]
    for i,arm in enumerate('LR'):
        v=poses[:,9*i:9*i+9]
        jerk=np.linalg.norm(np.diff(v[:,6:9],axis=0)/DT,axis=1)
        still=np.linalg.norm(v[:,3:6],axis=1)<.005
        borders=np.flatnonzero(np.diff(np.r_[False,still,False])).reshape(-1,2)
        stops=sum(1 for x,y in borders if x>0 and y<len(v) and y-x>=100)
        metrics.append(dict(arm=arm,rms_jerk_m_s3=float(np.sqrt(np.mean(jerk**2))) if jerk.size else NA,
            peak_jerk_m_s3=float(max(jerk)) if jerk.size else NA,
            length_m=float(np.linalg.norm(np.diff(v[:,:3],axis=0),axis=1).sum()) if len(v)>1 else NA,
            stops=stops if len(v) else NA))
    savecsv(folder/'smoothness.csv',metrics,list(metrics[0]))
    print('OK',len(data))
if __name__=='__main__':export(Path(sys.argv[1]))
