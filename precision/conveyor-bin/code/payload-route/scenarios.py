"""Scenario generation and plant-side perturbation. No truth input to NDO."""
import xml.etree.ElementTree as ET
import numpy as np

TASKS=('carry','precision','payload','dynamic')
MODES=('PD','FF','CTC','NDO')
GOAL=np.array([.49,.20,.205])
GATE_RISE_S=.9


def configure(world,task):
    if task not in TASKS:
        raise ValueError(task)
    if task=='dynamic':
        gate=ET.SubElement(world,'body',name='slider',mocap='true',pos='.49 0 .24')
        ET.SubElement(gate,'geom',name='gate',type='box',size='.165 .012 .08',
                      rgba='.10 .22 .96 1')
    if task=='precision':
        world.find('site').set('size','.026 .026 .0002')
        for axis in (0,1):
            for sign in (-1,1):
                pos=[.49,.2,.184]
                pos[axis]+=sign*.03
                size=[.034,.034,.004]
                size[axis]=.004
                size[1-axis]=.026 if axis else .034
                ET.SubElement(world,'geom',type='box',name=f'rim{axis}_{sign}',
                    pos=' '.join(map(str,pos)),size=' '.join(map(str,size)),
                    rgba='.16 .62 .54 1')
    if task=='payload':
        cube=world.find("body[@name='cube']")
        # 0.50 kg assembly with its centre of mass 6 mm off-centre.
        ET.SubElement(cube,'inertial',mass='.5',pos='.006 0 0',
                      diaginertia='.00018 .00018 .00018')


class Scenario:
    def __init__(self,task,force=10.,*,gate_rise_s=GATE_RISE_S):
        if not np.isfinite(gate_rise_s) or gate_rise_s<=0:
            raise ValueError('gate_rise_s must be finite and positive')
        self.gate_rise_s=gate_rise_s
        self.task=task
        self.force=force
        self.onset=None
        self.active=False
        self.lifted=False
        self.crossed=False
        self.estimate=np.zeros(7)
        self.rise=.155
        self.gate_hit=False
        self.clearance=np.inf
        self.passed_gate=False

    def observe_gate(self,m,d):
        import mujoco as mj
        gate=m.geom('gate').id
        self.gate_hit |= gate in d.contact.geom
        if self.onset is not None:
            cube=m.body('cube').geomadr[0]
            gap=mj.mj_geomDistance(m,d,gate,cube,1.,None)
            self.clearance=min(self.clearance,gap)
            self.passed_gate |= bool(abs(d.body('cube').xpos[1])<.005 and gap>0)

    def apply(self,m,d):
        x,y,z=d.body('cube').xpos
        self.lifted |= bool(z>.34)
        self.crossed |= bool(self.lifted and y>.06 and z>.345)
        if self.task=='dynamic':
            if self.onset is None and z>.245:
                self.onset=d.time
            if self.onset is not None:
                u=min(1.,(d.time-self.onset)/self.gate_rise_s)
                d.mocap_pos[0,2]=.24+self.rise*u*u*(3-2*u)
        if self.task=='payload':
            if self.lifted and self.onset is None:
                self.onset=d.time
            self.active=self.onset is not None and d.time-self.onset<2.5
            d.xfrc_applied[m.body('hand').id,1]=self.force if self.active else 0.

    def success(self,d):
        if self.task=='dynamic' and (self.gate_hit or not self.passed_gate):
            return False
        pos=d.body('cube').xpos
        err=np.linalg.norm(pos-GOAL)
        settled=np.linalg.norm(d.qvel[9:12])<.01 and np.linalg.norm(d.qvel[12:15])<.1
        if self.task=='precision':
            R=d.body('cube').xmat.reshape(3,3)
            extent=np.abs(R[:2]).sum(axis=1)*.025
            if np.any(abs(pos[:2]-GOAL[:2])+extent>.026) or abs(pos[2]-.205)>.0005:
                return False
        return bool(self.crossed and settled and sum(d.qpos[7:9])>.07 and
                    err<(.001 if self.task=='precision' else .015))
