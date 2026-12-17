"""Compute TCP metrics from raw 500 Hz samples, without temporal filtering."""
import numpy as np
from pathlib import Path
from servo_log import table,NA

def calculate(folder,stop_speed=None,stop_seconds=None):
    folder=Path(folder)
    x=np.genfromtxt(folder/'trajectory.csv',names=True,delimiter=',',ndmin=1)
    if not len(x):return []
    if not np.allclose(np.diff(x['sim_s']),.002,atol=1e-9):raise ValueError('Missing simulation samples')
    rows=[]
    for attempt in np.unique(x['attempt']):
        a=x[x['attempt']==attempt]
        for src in ('actual','desired'):
            def vec(field):return np.column_stack([a[f'{src}_{field}_{axis}'] for axis in 'xyz'])
            p,v,acc=map(vec,['p_m','v_m_s','a_m_s2'])
            jerk=np.linalg.norm(np.diff(acc,axis=0)/.002,axis=1)
            stops=NA
            if stop_speed is not None and stop_seconds is not None:
                slow=np.linalg.norm(v,axis=1)<stop_speed
                bounds=np.flatnonzero(np.diff(np.r_[False,slow,False])).reshape(-1,2)
                stops=sum(1 for i,j in bounds if i and j<len(a) and (j-i)*.002>=stop_seconds)
            rows.append(dict(attempt=int(attempt),source=src,samples=len(a),
                rms_jerk_m_s3=np.sqrt(np.mean(jerk**2)) if len(jerk) else NA,
                peak_jerk_m_s3=jerk.max() if len(jerk) else NA,
                path_m=np.linalg.norm(np.diff(p,axis=0),axis=1).sum(),
                internal_stops=stops,stop_speed_m_s=NA if stop_speed is None else stop_speed,
                stop_seconds=NA if stop_seconds is None else stop_seconds))
    table(folder/'smoothness.csv',list(rows[0]),rows)
    return rows
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    parser.add_argument('--stop-speed',type=float)
    parser.add_argument('--stop-seconds',type=float)
    args=parser.parse_args()
    if (args.stop_speed is None)!=(args.stop_seconds is None):parser.error('Supply both thresholds or neither')
    calculate(**vars(args))
