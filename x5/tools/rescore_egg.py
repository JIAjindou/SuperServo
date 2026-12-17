"""Re-evaluate unmodified 500 Hz egg trials with the current Task checker."""
import csv, json, sys
from pathlib import Path
import numpy as np
from telemetry import DTYPE
from control import Bench

def replay(root, row):
    folder = (root / row['log']).with_suffix('.data')
    data = np.fromfile(folder / 'raw.bin', dtype=DTYPE)
    if len(data) != int(row['samples']) or not len(data) or row['task'] != 'fill_egg_holder':
        raise ValueError(folder)
    events = map(json.loads, (folder / 'events.jsonl').read_text().splitlines())
    start = next(e['submit_elapsed_s'] for e in events if e['event']=='submitted')
    b = Bench(row['mode'])
    times = {}
    for i, r in enumerate(data):
        if not (np.array_equal(b.d.qpos[-16:],r['q']) and np.array_equal(b.d.qvel[-16:],r['dq'])
                and b.d.qpos[0] == r['hinge_rad']):
            raise ValueError(f'Replay divergence at {folder}, step {i}')
        b.step(r['q_ref'],r['dq_ref'],r['ddq_ref'])
        if b.elapsed % 5 == 0 and b.t.score >= 90:
            # Next pre-step sample timestamps the completed physics step.
            wall = round(data[i+1]['wall_elapsed_s']-start,3) if i+1<len(data) else 'NA'
            times.setdefault(b.t.score,(wall,round(b.elapsed*.002,3)))
    four = times.get(90,('NA','NA'))
    success = times.get(100,('NA','NA'))
    return dict(trial=row['trial'],method=row['method'],original_score=row['score'],
                score=100 if 100 in times else b.t.score,peak=b.peak,success=int(100 in times),
                four_wall_s=four[0],four_sim_s=four[1],success_wall_s=success[0],
                success_sim_s=success[1],verified_samples=len(data))

if __name__ == '__main__':
    root = Path(sys.argv[1])
    with (root/'summary.csv').open() as f:
        rows = [replay(root,row) for row in csv.DictReader(f)]
    with (root/'rescored.csv').open('x',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print((root/'rescored.csv').read_text())
