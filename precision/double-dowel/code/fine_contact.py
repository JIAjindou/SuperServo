"""Microstep simulation. Contacts are logged for offline scoring only."""
import numpy as np
import mujoco as mj

def configure(m,n=8):
    m.opt.timestep=.002/n
    m.opt.iterations=150
    m.opt.tolerance=1e-11
    m.opt.ccd_tolerance=1e-10
    m.opt.ccd_iterations=100
    for j in range(m.ngeom):
        g=m.geom(j)
        if m.body(m.geom_bodyid[j]).name.endswith('Die'):
            g.priority[0]=1
            g.solref[:]=(2.2*m.opt.timestep,1.)
            g.solimp[:3]=(.999,.9999,.00001)
    return m

class Microsteps:
    def __init__(self,m,folder,native=True,pair=("Twin","TwinDie"),second=None):
        self.advance=None
        if native:
            from native_step import advance
            self.advance=advance
        self.n=round(.002/m.opt.timestep)
        assert abs(self.n*m.opt.timestep-.002)<1e-12
        if self.advance:
            import ctypes
            self.buf=ctypes.create_string_buffer(100*self.n)
        self.a,self.b=(m.body(name).id for name in pair)
        self.extra=tuple(m.body(name).id for name in second) if second else (-1,-1)
        self.fp=(folder/'contact_substeps.csv').open('x')
        self.fp.write('sim_s,contacts,overlap_mm'+(',hex_contacts,hex_overlap_mm' if second else '')+'\n')
    def step(self,m,d):
        if self.advance:
            acc=np.empty(m.nv,dtype=np.float64)
            size=self.advance(m._address,d._address,self.n,self.a,self.b,*self.extra,acc.ctypes.data,self.buf,len(self.buf))
            if size<0:raise RuntimeError('contact log buffer overflow')
            self.fp.write(self.buf.value.decode('ascii'))
            return acc
        for k in range(self.n):
            t=d.time
            mj.mj_step(m,d)
            if k==0:acc=d.qacc.copy()
            count=count2=0
            peak2=0.
            peak=0.
            for c in d.contact:
                i,j=c.geom
                a,b=m.geom_bodyid[i],m.geom_bodyid[j]
                if (a,b)==self.extra or (b,a)==self.extra:
                    count2+=1
                    peak2=max(peak2,-1000*c.dist)
                if (a==self.a and b==self.b) or (a==self.b and b==self.a):
                    count+=1
                    peak=max(peak,-1000*c.dist)
            suffix=f',{count2},{peak2:.9g}' if self.extra[0]>=0 else ''
            self.fp.write(f'{t:.8f},{count},{peak:.9g}{suffix}\n')
        return acc
