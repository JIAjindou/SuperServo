"""Three free aluminium parts and bolted female dies. All dimensions below in mm."""
import numpy as np
import mujoco as mj
from world import add,vec
Y=(-158,0,158)
# Rectangular cross sections of prongs, local x0,x1,y0,y1. One-sided clearance.
PARTS=[('Square',[(-12,12,-12,12)],2.5),
       ('Twin',[(-9,9,-15,-6),(-9,9,6,15)],1.5),
       ('Key',[(-11,11,-10,10),(0,8,10,16)],1.)]
def metric(x):return vec(np.asarray(x)*.001)
def polygons(xml,w):return scene(xml,w,True)
def scene(xml,w,poly=False,indices=None,custom=None):
    a=xml.find('asset')
    for name,rgb,spec,shin in [
        ('mill','.56 .61 .65',.39,.52),('tool','.22 .30 .37',.61,.51),
        ('bolt','.075 .11 .15',.67,.24),('bed','.085 .125 .16',.18,.27),
        ('copper','.9 .38 .11',.57,.28),('blue','.055 .5 .73',.55,.38),('amber','.98 .69 .1',.45,.33)]:
        add(a,'material',name=name,rgba=rgb+' 1',specular=str(spec),shininess=str(shin))
    xml.find('visual/headlight').attrib.update(ambient='.33 .34 .36',diffuse='.22 .22 .24')
    add(w,'light',type='directional',pos='.2 -.4 1.5',dir='-.32 .3 -1',diffuse='.51 .48 .44',specular='.41 .38 .31')
    add(w,'light',type='directional',pos='-.4 .6 1.1',dir='.5 -.3 -1',diffuse='.21 .25 .31',castshadow='false')
    def block(parent,center,dims,mat,name=None,visual=False):
        kw=dict(name=name) if name else {}
        if visual:kw.update(mass='0',contype='0',conaffinity='0')
        add(parent,'geom',type='box',pos=metric(center),size=metric(np.array(dims)/2),material=mat,density='2700',**kw)
    block(w,(300,0,-25),(2600,3200,50),'bed','bench')
    for i,(name,prongs,gap) in enumerate(PARTS):
        if indices is not None and i not in indices:continue
        tag=['copper','blue','amber'][i]
        y=Y[i]
        block(w,(315,y,32),(94,94,64),'tool')
        block(w,(315,y,60),(94.2,94.2,2),tag,visual=True)
        part=add(w,'body',name=name,pos=metric((315,y,90.1)))
        add(part,'freejoint')
        die=add(w,'body',name=name+'Die',pos=metric((525,y,0)))
        block(die,(0,0,34),(106,106,68),'tool')
        block(die,(0,0,60),(106.2,106.2,2),tag,visual=True)
        if poly:
            import polygon_parts
            polygon_parts.build(a,part,die,i,tag,gap)
        else:
            block(part,(0,0,15),(40,40,30),'mill',name+'Cap')
            for k,(x0,x1,y0,y1) in enumerate(prongs):
                block(part,((x0+x1)/2,(y0+y1)/2,-13),(x1-x0,y1-y0,26),'mill',name+str(k))
                block(part,((x0+x1)/2,(y0+y1)/2,30.01),(x1-x0,y1-y0,.02),tag,visual=True)
            # Decompose the solid around the opening, leaving the cavity empty.
            holes=[(l-gap,r+gap,b-gap,t+gap) for l,r,b,t in prongs]
            edges=sorted({-53,53,*[v for h in holes for v in h[:2]]})
            for l,r in zip(edges,edges[1:]):
                spans=sorted((b,t) for x0,x1,b,t in holes if x0<=l and x1>=r)
                lo=-53
                for hi,end in spans+[(53,53)]:
                    if hi>lo:block(die,((l+r)/2,(hi+lo)/2,84),(r-l,hi-lo,32),'mill')
                    lo=max(lo,end)
        die_details(die,i,tag,block)
        block(w,(315,y,64.05),(83,83,.1),'bolt',visual=True)
    for y in range(-800,801,100):
        block(w,(300,y,.01),(2450,2,.02),'bolt',visual=True)
    for x in range(-500,1201,100):
        for y in range(-550,551,100):
            add(w,'geom',type='cylinder',pos=metric((x,y,.025)),size='.004 .00002',material='bolt',contype='0',conaffinity='0')
    for name,pos,axes,fovy in [('top','.42 0 1.10','0 1 0 -1 0 0','28'),
            ('front','1.36 0 .40','0 1 0 -.28 0 1','34'),
            ('side','.46 -1.08 .39','1 0 0 0 .25 1','30')]:
        add(w,'camera',name=name,pos=pos,xyaxes=axes,fovy=fovy)
    if custom:custom(xml,w)
    return mj.MjModel.from_xml_string(__import__('xml.etree.ElementTree',fromlist=['tostring']).tostring(xml,encoding='unicode'))

def die_details(die,i,tag,block):
    for x in (-40,40):
        for v in (-40,40):
            add(die,'geom',type='cylinder',pos=metric((x,v,100.01)),size='.0045 .00001',material='bolt',contype='0',conaffinity='0')
            add(die,'geom',type='cylinder',pos=metric((x,v,100.08)),size='.0034 .00005',material='tool',contype='0',conaffinity='0')
            add(die,'geom',type='cylinder',pos=metric((x,v,100.15)),size='.0018 .00004',material='bolt',contype='0',conaffinity='0')
    for z in (5,51,65):
        block(die,(0,0,z),(106.15,106.15,1.5),'bolt',visual=True)
    block(die,(53.1,0,31),(.2,69,23),'bolt',visual=True)
    for j in range(i+1):
        block(die,(53.25,9*(j-i/2),31),(.15,5,13),tag,visual=True)
