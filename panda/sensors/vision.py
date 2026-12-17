"""Features from calibrated images only. No state or scene metadata."""
import json
from pathlib import Path
import numpy as np

def calibration():
    data=json.loads(Path(__file__).with_name('calibration.json').read_text())
    return {name:{k:np.array(v) for k,v in entry.items()} for name,entry in data.items()}

def features(rgb,depth,cal):
    r,g,b=rgb.astype(float).transpose(2,0,1)
    def surface(mask,minimum=14):
        v,u=np.where(mask & np.isfinite(depth) & (depth>.1) & (depth<3))
        if len(u)<minimum:return None
        uv=np.stack([u,v,np.ones(len(u))])
        ray=np.einsum('ij,jk->ik',cal['R']@np.linalg.inv(cal['K']),uv)
        points=(ray*depth[v,u]).T+cal['origin']
        top=np.percentile(points[:,2],93)
        flat=points[abs(points[:,2]-top)<.0025]
        if len(flat)<6:return None
        center=(flat.min(0)+flat.max(0))*500
        center[2]=np.median(flat[:,2])*1000
        return np.round(center,1)
    return dict(cube=surface((r>90)&(r>3*g)&(r>3*b)),
                pad=surface((g>70)&(g>2*r)&(g>1.4*b)),
                wall=surface((r>90)&(g>.36*r)&(g<.67*r)&(b<.46*g)),
                gate=surface((b>85)&(b>1.8*g)&(b>2*r)))
def text(x):
    if x is None:return 'not visible'
    return ' '.join('%.1f'%v for v in x)

def dynamic_route(f):
    # Generic relative approach offsets in mm and original timing profile.
    # Use only initial measurements, never live changes or future gate heights.
    if any(f[key] is None for key in ('cube','pad','gate')): raise ValueError('Missing RGB-D')
    a,b,c=f['cube'];x,y,z=f['pad']; h=f['gate'][2]
    pick=c-25; drop=z+28
    rows=[(a+30,b/2,h+140,.9,1),(a,b+10,h+45,.65,1),
          (a,b,pick+70,.55,1),(a,b,pick,.65,0,'stop'),
          (a,b,pick+75,1.2,0),(a,b+30,h+65,1.6,0),
          ((a+x)/2,(b+y)/2,h+135,2.6,0),(x,y-30,h+65,2.6,0),
          (x,y,drop+72,1.6,0),(x,y,drop,1.2,0,'stop'),
          (x,y,drop+87,.65,1),(x-10,y-15,drop+207,.85,1)]
    return '\n'.join(' '.join([*(f'{v:.1f}' for v in row[:3]),*map(str,row[3:])]) for row in rows)
