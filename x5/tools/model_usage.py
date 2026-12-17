"""Validate a provider-side trace for one trial. Never infer API usage from GUI events.

Usage: python model_usage.py runs/NAME.data provider.jsonl
First line must explicitly attest coverage:
{"kind":"coverage","source_log":"NAME.jsonl","complete":true,"model":"..."}
Then one JSON object per actual model call, e.g. kind=call, id, start_ns,
end_ns, input_images, input_tokens, output_tokens, api_cost_usd.
Optional explicit planner events: kind=initial_plan, duration_s, waypoints;
kind=replan, timestamp_ns, changed_points. Set plans_complete:true on the
coverage record only if the planner log also covers the full trial.
"""
import sys,csv,json,math
from pathlib import Path
from decimal import Decimal

NA='NA'
def write(path,rows,fields):
    with path.open('x',newline='') as f:
        out=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore')
        out.writeheader()
        for row in rows:out.writerow({k:row.get(k,NA) if row.get(k) is not None else NA for k in fields})
def load(folder,source):
    meta=json.loads((folder/'manifest.json').read_text())
    original=source.read_bytes()
    rows=[json.loads(line) for line in original.splitlines() if line.strip()]
    head=rows.pop(0)
    if head['kind']!='coverage' or head['source_log']!=meta['source_log']:
        raise ValueError('Trace must refer to this exact trial')
    if any(r['kind'] not in ['call','initial_plan','replan'] for r in rows):
        raise ValueError('Unknown event type')
    calls=[r for r in rows if r['kind']=='call']
    if len({c['id'] for c in calls})!=len(calls):raise ValueError('Duplicate call ID')
    plans=[r for r in rows if r['kind']=='initial_plan']
    if len(plans)>1:raise ValueError('Multiple initial plans')
    changes=[r for r in rows if r['kind']=='replan']
    for c in calls:
        if all(type(c.get(k)) is int for k in ('start_ns','end_ns')):
            c['duration_s']=(c['end_ns']-c['start_ns'])/1e9
            if c['duration_s']<0:raise ValueError('Negative call duration')
        else:c['duration_s']=NA
    def total(key,items,complete):
        values=[c.get(key) for c in items]
        if not complete or any(type(v) not in (int,float) or not math.isfinite(v) or v<0 for v in values):return NA
        return sum(Decimal(str(v)) for v in values)
    complete=head.get('complete') is True
    pc=head.get('plans_complete') is True
    plan=plans[0] if plans else {}
    row=dict(source_log=meta['source_log'],model=head.get('model',NA),
             model_calls=len(calls) if complete else NA,first_plan_s=plan.get('duration_s',NA),
             initial_model_waypoints=plan.get('waypoints',NA),
             model_replans=len(changes) if pc else NA,
             model_changed_points=total('changed_points',changes,pc),
             inference_total_s=total('duration_s',calls,complete))
    for field in ['input_images','input_tokens','output_tokens','api_cost_usd']:
        row[field]=total(field,calls,complete)
    dest=folder/'provider'
    dest.mkdir(exist_ok=False)
    (dest/'original.jsonl').write_bytes(original)
    write(dest/'calls.csv',calls,'id start_ns end_ns duration_s input_images input_tokens output_tokens api_cost_usd'.split())
    write(dest/'plans.csv',plans+changes,'kind timestamp_ns duration_s waypoints changed_points'.split())
    write(dest/'usage.csv',[row],list(row))
if __name__=='__main__':load(Path(sys.argv[1]),Path(sys.argv[2]))
