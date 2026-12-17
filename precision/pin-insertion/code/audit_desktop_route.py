"""Audit user-interface route revisions in a finished trial, offline only."""
from pathlib import Path
import json,sys,csv
def audit(folder):
    events=[json.loads(x) for x in (folder/'events.jsonl').read_text().splitlines()]
    assert events[-1]['event']=='end'
    last=[]
    patches=[]
    pending=None
    source=None
    for e in events:
        kind=e['event']
        if kind in ('route_requested','patch_requested'):
            source=kind
            pending=e
        if kind=='submission':
            assert pending is not None, 'unattributed submission'
            points=e['points']
            if source=='patch_requested':
                requested=set()
                n=len(last)
                for part in pending['raw'].split('|'):
                    key=part.split()[0]
                    if key=='+':
                        n+=1
                        requested.add(n)
                    else:requested.add(int(key))
                changes=[i+1 for i,(a,b) in enumerate(zip(last,points)) if a!=b]
                changes.extend(range(len(last)+1,len(points)+1))
                assert changes and set(changes)<=requested and n==len(points)
                for idx in changes:
                    patches.append(dict(sim_s=e['sim_s'],wall_s=e['wall_s'],moving=pending['moving'],
                    active_row=pending['done']+1,edited_row=idx,future=idx>pending['done']+1,
                    old=last[idx-1] if idx<=len(last) else 'append',new=points[idx-1]))
            last=points
            pending=None
    with (folder/'patches.csv').open('w') as fp:
        w=csv.DictWriter(fp,fieldnames='sim_s wall_s moving active_row edited_row future old new'.split())
        w.writeheader()
        w.writerows(patches)
    print('requests',sum(e['event']=='patch_requested' for e in events),'accepted',sum(e['event']=='patch_result' and e['accepted'] for e in events),'future',sum(p['future'] for p in patches))
    for p in patches:print(p)
if __name__=='__main__':audit(Path(sys.argv[1]))
