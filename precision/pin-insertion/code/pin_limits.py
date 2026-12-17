import json, metal, world
import numpy as np, mujoco as mj
from pathlib import Path
import xml.etree.ElementTree as ET
def rebuild(i,gap,single=True,wrist=False):
    if not single:raise ValueError('Single octagon only')
    old=json.loads(Path(__file__).with_name('layouts.json').read_text())[str(i)]
    def setup(xml,w):
        saved=metal.PARTS[1]
        metal.PARTS[1]=(*saved[:2],gap)
        try:metal.scene(xml,w,True,indices=(1,))
        finally:metal.PARTS[1]=saved
        delta=np.array(old['part'])-np.array([.315,0,.0901])
        w.find("body[@name='TwinDie']").set('pos',world.vec(old['die']))
        w.find("body[@name='Twin']").set('pos',world.vec(old['part']))
        for g in w.findall('geom'):
            p=np.fromstring(g.get('pos'),sep=' ')
            if np.isclose(p[0],.315):g.set('pos',world.vec(p+delta))
        if wrist:world.wrist_rgb(w)
        m=mj.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'))
        assert m.nq==25
        return m
    return world.scene(setup)
