"""Verify egg scores and replay tube trials without modifying recorded files."""
import csv,json
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from telemetry import DTYPE
from control import Bench,ROOT
from rescore_egg import replay

def score_one(args):
    root,row=args
    if row['task']=='fill_egg_holder':
        result=replay(root,row)
        saved=next(x for x in csv.DictReader((root/'rescored.csv').open()) if x['trial']==row['trial'])
        if any(str(v)!=saved[k] for k,v in result.items()):raise ValueError((saved,result))
        return result
    folder=(root/row['log']).with_suffix('.data')
    data=np.fromfile(folder/'raw.bin',dtype=DTYPE)
    if not len(data) or len(data)!=int(row['samples']):raise ValueError(folder)
    start=next(e['submit_elapsed_s'] for e in map(json.loads,(folder/'events.jsonl').read_text().splitlines()) if e['event']=='submitted')
    b=Bench(row['mode'],'insert_tubes')
    lifts={}
    for i,r in enumerate(data):
        if not (np.array_equal(b.d.qpos[-16:],r['q']) and np.array_equal(b.d.qvel[-16:],r['dq'])):
            raise ValueError(f'Divergence at {folder}, sample {i}')
        b.step(r['q_ref'],r['dq_ref'],r['ddq_ref'])
        if len(lifts)!=len(b.t.lifted):
            for k in b.t.lifted-lifts.keys():
                lifts[k]=(round(r['wall_elapsed_s']-start,3),round(b.elapsed*.002,3))
    if b.t.points!=int(row['score']):raise ValueError((folder,b.t.points))
    return dict(trial=row['trial'],method=row['method'],original_score=row['score'],score=b.t.score,
                peak=b.peak,reason=row['reason'],unique_lifts=len(lifts),verified_samples=len(data),
                **{f'{name}_{clock}_s':lifts.get(k,('NA','NA'))[j] for k,name in enumerate(['blue','gold','red']) for j,clock in enumerate(['wall','sim'])})

def main():
    jobs=[]
    for task in ['Insert Tubes','Fill Egg Holder']:
        for p in sorted((ROOT/'Results'/task).glob('*/summary.csv'),reverse=True):
            for row in csv.DictReader(p.open()):jobs.append((p.parent,row))
    groups={}
    with ProcessPoolExecutor(max_workers=4) as pool:
        for (root,row),result in zip(jobs,pool.map(score_one,jobs)):
            print(root.name,result,flush=True)
            groups.setdefault(root,[]).append(result)
    for root,rows in groups.items():
        if 'unique_lifts' in rows[0]:
            with (root/'rescored_lifts.csv').open('w',newline='') as f:
                w=csv.DictWriter(f,rows[0].keys())
                w.writeheader()
                w.writerows(rows)
if __name__=='__main__':main()
