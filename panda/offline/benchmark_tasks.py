import csv
import json
from pathlib import Path
import numpy as np
from cameras import models_for
from live import Live
from scenarios import GOAL,MODES


def run(task,mode,m,force):
    live=Live(m,mode,task=task)
    s=live.scenario
    s.force=force
    live.demo=json.loads(Path(__file__).with_name('waypoints.json').read_text())
    live.advance_demo()
    errors=[]
    load=[]
    stable=0
    for k in range(4000):
        live.step()
        if live.error:
            break
        e=1000*np.linalg.norm(live.reference()[0]-live.d.site('tcp').xpos)
        errors.append(e)
        if s.active:
            load.append(e)
        stable=stable+1 if s.success(live.d) else 0
    rms=lambda v:round(float(np.sqrt(np.mean(np.square(v)))),4) if v else ''
    return dict(task=task,mode=mode,force_N=force,onset_s=round(s.onset,3) if s.onset else '',
                rmse_mm=rms(errors),loaded_rmse_mm=rms(load),
                placement_mm=round(float(1000*np.linalg.norm(live.d.body('cube').xpos-GOAL)),4),
                lifted=s.lifted,crossed=s.crossed,success=stable>=100 and not live.error,fault=live.error)


if __name__=='__main__':
    Path('results').mkdir(exist_ok=True)
    with open('results/tasks.csv','w',newline='') as f:
        writer=None
        for task in ['payload','precision']:
            models=models_for(task)
            for force in ([10,0] if task=='payload' else [0]):
                for mode in MODES:
                    row=run(task,mode,models[mode],force)
                    if writer is None:
                        writer=csv.DictWriter(f,fieldnames=row)
                        writer.writeheader()
                    writer.writerow(row)
                    f.flush()
                    print(*row.values(),flush=True)
