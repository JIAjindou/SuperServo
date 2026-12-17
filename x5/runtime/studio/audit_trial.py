"""Usage: python audit_trial.py runs/<batch>_summary.csv. Read only."""
import csv,sys,json,subprocess
from pathlib import Path
import numpy as np
from telemetry import DTYPE,DT

def audit(directory,row):
    name=directory/row['log']
    folder=name.with_suffix('.data')
    trial=json.loads((folder/'manifest.json').read_text())
    log=[json.loads(s) for s in name.read_text().splitlines()]
    events=[json.loads(s) for s in (folder/'events.jsonl').read_text().splitlines()]
    data=np.fromfile(folder/'raw.bin',dtype=DTYPE)
    n=len(data)
    assert trial['mode']==row['mode'] and trial['score']==int(row['score'])==log[-1]['score']
    assert n==int(row['samples'])==trial['samples'] and abs(n*DT-float(row['seconds']))<1e-6
    assert np.allclose(data['sim_s'],np.arange(n)*DT,atol=1e-9,rtol=0)
    if row['mode']=='NDO':
        with (folder/'observer.csv').open() as f:
            assert len(f.readline().strip().split(','))==13
            obs=np.loadtxt(f,delimiter=',',ndmin=2) if n else np.empty((0,13))
        assert obs.shape==(n,13) and np.isfinite(obs).all()
        assert np.allclose(obs[:,0],data['sim_s'],atol=1e-9,rtol=0)
    assert (np.diff(data['wall_elapsed_s'])>=0).all()
    assert trial['decisions_submitted']==sum(e['event']=='submitted' for e in events)
    assert trial['decisions_accepted']+trial['decisions_rejected']==trial['decisions_submitted']
    assert trial['path_submissions']==sum(e.get('path_submission',False) for e in events)
    assert trial['trajectory_updates']==sum(e['event']=='trajectory_update' for e in events)
    assert trial['online_edits']==sum(bool(e.get('online_edit')) for e in events) and trial['model_calls']=='NA'
    if 'new_routes' in trial:
        plans=[e for e in events if e['event']=='route']
        revisions=[e for e in events if e['event']=='revision']
        assert trial['new_routes']==len(plans)
        assert trial['route_revisions']==len(revisions)
        assert trial['route_submissions']==len(plans)+len(revisions)
        for arm,key in [('L','left_initial_waypoints'),('R','right_initial_waypoints')]:
            assert trial[key]==next((len(e['points']) for e in plans if e['arm']==arm),'NA')
    with (folder/'trajectory.csv').open() as f:
        cols=f.readline().strip().split(',')
        a=np.loadtxt(f,delimiter=',',ndmin=2) if n else np.empty((0,len(cols)))
    assert a.shape==(n,139)
    if trial['task']!='fill_egg_holder':
        assert np.isnan(a[:,4]).all()
        a=np.delete(a,4,axis=1)
    assert np.isfinite(a).all()
    for arm in 'LR':
        for kind in ['desired','actual']:
            for der in ['pos','vel','acc']:
                for axis in 'xyz':assert f'{arm}_tcp_{kind}_{der}_{axis}' in cols
    assert len(list(csv.DictReader((folder/'smoothness.csv').open())))==2
    assert int(row['video_ok'])==1
    video=directory/row['video']
    out=subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=width,height,duration','-of','json',str(video)])
    info=json.loads(out)['streams'][0]
    assert info['width']==1920 and float(info['duration'])>=float(row['wall_seconds'])-.25
    assert trial['video']==video.name
    print(name.stem,'OK',n,'samples',row['score'],'points',trial['decisions_submitted'],'decisions',info['duration'],'s video')
if __name__=='__main__':
    table=Path(sys.argv[1])
    rows=list(csv.DictReader(table.open()))
    for row in rows:audit(table.parent,row)
