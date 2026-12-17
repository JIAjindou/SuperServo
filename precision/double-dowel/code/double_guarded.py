"""Replay the same references with firmer, in-range finger stops."""
from paired_gpu import run
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import sys
if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--clearance-mm',type=float,default=None)
    args=parser.parse_args()
    src,root=args.source,args.output
    root.mkdir(parents=True,exist_ok=False)
    with ProcessPoolExecutor(max_workers=2) as pool:
        jobs=[pool.submit(run,src,root,m,finger_guard=True,clearance=args.clearance_mm) for m in ('NDO','PD','FF','CTC')]
        for job in jobs:job.result()
