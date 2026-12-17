"""Image calibration using luminous marker positions on a surveyed jig in an empty scene."""
from pathlib import Path
import json, numpy as np, mujoco as mj, xml.etree.ElementTree as ET
from cameras import mount, W,H,VIEWS

def render_jig():
    xml=ET.fromstring('<mujoco><asset><material name="dot" emission="1" rgba="1 1 1 1"/></asset><worldbody><body mocap="true"><geom type="sphere" size=".012" material="dot"/></body></worldbody></mujoco>')
    mount(xml.find('worldbody'))
    m=mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
    d=mj.MjData(m)
    samples={k:[] for k in VIEWS}
    with mj.Renderer(m,H,W) as r:
        for x in (.28,.41,.54,.67):
            for y in (-.25,-.125,0,.125,.25):
                for z in (.15,.29,.45,.54):
                    d.mocap_pos[0]=x,y,z
                    mj.mj_forward(m,d)
                    for name in VIEWS:
                        r.update_scene(d,camera=name)
                        mask=r.render()[:,:,0].astype(float)
                        v,u=np.where(mask>12)
                        if len(u)<12 or min(v)<1 or max(v)>=H-1 or min(u)<1 or max(u)>=W-1:continue
                        samples[name].append([x,y,z,np.average(u,weights=mask[v,u]),np.average(v,weights=mask[v,u])])
    return samples

def solve(rows):
    f=H/2/np.tan(np.deg2rad(47)/2)
    K=np.array([[f,0,(W-1)/2],[0,f,(H-1)/2],[0,0,1.]])
    a=np.array(rows); P=np.c_[a[:,:3],np.ones(len(a))]
    u,v=((a[:,3:]-K[:2,2])/f).T
    O=np.zeros_like(P)
    M=np.linalg.svd(np.r_[np.c_[P,O,-P*u[:,None]],np.c_[O,P,-P*v[:,None]]],full_matrices=False)[2][-1].reshape((3,4))
    M/=np.cbrt(np.linalg.det(M[:,:3]))
    U,_,V=np.linalg.svd(M[:,:3]); R=U@V;t=M[:,3]
    def project(R,t):
        rays=a[:,:3]@R.T+t
        return (rays[:,:2]/rays[:,2:]*f+K[:2,2]-a[:,3:]).ravel()
    def delta(w):
        u,s,v=np.linalg.svd(np.eye(3)+np.cross(np.eye(3),w));return u@v
    for _ in range(8):
        e=project(R,t)
        J=np.stack([(project(delta(h[:3])@R,t+h[3:])-e)/1e-6 for h in np.eye(6)*1e-6],1)
        step=np.linalg.lstsq(J,-e,rcond=None)[0]
        R=delta(step[:3])@R;t=t+step[3:]
    rms=float(np.sqrt(np.mean(project(R,t)**2)))
    assert rms<.5 and len(rows)>30,(len(rows),rms)
    return dict(K=K.tolist(),R=R.T.tolist(),origin=(-R.T@t).tolist(),rms_px=rms)

if __name__=='__main__':
    b=Path(__file__).parent
    samples=render_jig()
    (b/'jig.json').write_text(json.dumps(samples))
    cal={k:solve(v) for k,v in samples.items()}
    (b/'calibration.json').write_text(json.dumps(cal,indent=2))
    print([(k,len(samples[k]),v['rms_px']) for k,v in cal.items()])
