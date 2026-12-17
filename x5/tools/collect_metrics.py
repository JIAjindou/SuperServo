"""Backfill tracking metrics using saved trajectories. Preserve live outcomes."""
import csv,json,sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from telemetry import ROOT,DTYPE,tracking_error,savecsv

def read(path):
    with path.open() as f:return list(csv.DictReader(f))

def collect(row):
    movie=ROOT/'Results'/row['video_from_results']
    folder=movie.with_suffix('.data')
    meta=json.loads((folder/'manifest.json').read_text())
    raw=np.memmap(folder/'raw.bin',dtype=DTYPE,mode='r')
    assert len(raw)==meta['samples'] and meta['controller_hz']==500
    cols=[f'{arm}_tcp_{kind}_pos_{axis}' for kind in ['actual','desired'] for arm in 'LR' for axis in 'xyz']
    with (folder/'trajectory.csv').open() as f:
        header=f.readline().strip().split(',')
        values=np.loadtxt(f,delimiter=',',usecols=[header.index(k) for k in ['sim_s']+cols])
    np.testing.assert_allclose(values[:,0],raw['sim_s'],atol=1e-6,rtol=0)
    pos=values[:,1:].reshape(len(raw),2,2,3)
    tracking_error(folder,raw,pos[:,0],pos[:,1])
    smooth=read(folder/'smoothness.csv')
    errors=read(folder/'control_error.csv')
    assert [r['arm'] for r in smooth]==[r['arm'] for r in errors]==['L','R']
    usage=folder/'provider'/'usage.csv'
    calls=(read(usage)[0] if usage.exists() else meta).get('model_calls','NA')
    duration=float(row['recorded_wall_s'])
    row.update(model_calls=calls,model_calls_per_min=float(calls)*60/duration if calls!='NA' and duration else 'NA',
               decisions_per_min=int(row['submitted_decisions'])*60/duration if duration else 'NA')
    return row,[dict(batch=row['batch'],method=row['method'],task=row['task'],**{**s,**e}) for s,e in zip(smooth,errors)]

if __name__=='__main__':
    dest=Path(sys.argv[1])
    with ProcessPoolExecutor(3) as pool:results=list(pool.map(collect,read(dest/'trials.csv')))
    trials=[r for r,_ in results]
    arms=[a for _,pair in results for a in pair]
    savecsv(dest/'timing_and_usage.csv',trials,list(trials[0]))
    savecsv(dest/'arm_metrics.csv',arms,list(arms[0]))
    print(len(trials),len(arms))
