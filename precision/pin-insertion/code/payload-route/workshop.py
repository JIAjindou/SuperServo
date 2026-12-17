import xml.etree.ElementTree as ET
import numpy as np


def decorate(xml, w):
    xml.set('model', 'Panda Workshop')
    ET.SubElement(xml, 'statistic', extent='1.6', center='.3 0 .3')
    add = ET.SubElement
    a = xml.find('asset')
    add(a,'texture',name='oak',type='2d',builtin='flat',width='512',height='512')
    add(a,'material',name='veneer',texture='oak',specular='.22',shininess='.35')
    add(a,'material',name='steel',rgba='.16 .21 .24 1',specular='.7',shininess='.55')
    add(a,'texture',type='skybox',builtin='gradient',rgb1='.45 .6 .72',rgb2='.9 .92 .95',width='128',height='512')
    vis = add(xml,'visual')
    add(vis,'headlight',ambient='.36 .36 .38',diffuse='.25 .25 .25',specular='.12 .12 .12')
    add(vis,'quality',shadowsize='2048')
    add(w,'light',pos='1 -.7 1.8',dir='-.45 .5 -1',type='directional',diffuse='.67 .63 .56',specular='.45 .45 .45')
    add(w,'light',pos='-.4 1 1.4',dir='.5 -1 -1',type='directional',castshadow='false',diffuse='.28 .33 .4')
    floor = w.find("geom[@type='plane']")
    floor.set('pos','0 0 -.76')
    floor.set('rgba','.22 .25 .28 1')
    table = w.find("geom[@name='table']")
    table.set('rgba','0 0 0 0')
    wall = w.find("geom[@name='wall']")
    wall.set('rgba','.92 .49 .08 1')

    def box(x,y,z,l,b,h,c='steel'):
        attrs = {'rgba': c} if ' ' in c else {'material': c}
        add(w,'geom',type='box',pos=f'{x} {y} {z}',size=f'{l/2} {b/2} {h/2}',
            contype='0',conaffinity='0',**attrs)

    for i in range(-4,5):
        for j in range(-4,5):
            box(i*.6,j*.6,-.757,.596,.596,.006,'.46 .5 .52 1')
    box(.24,0,-.031,1.12,1.22,.062,'veneer')
    box(.49,0,.156,.44,.72,.048,'veneer')
    for s in (-1,1):
        box(.24,s*.54,-.1,1.04,.055,.08)
        box(.49,s*.325,.066,.41,.045,.132)
        for x in (-.23,.71):
            box(x,s*.54,-.41,.064,.064,.69)
        for x in (.316,.664):
            box(x,s*.018,.192,.028,.006,.024)
        box(.49,s*.016,.306,.376,.002,.009)
    box(0,0,-.001,.206,.206,.004)
    for x in (-.084,.084):
        for y in (-.084,.084):
            add(w,'geom',type='cylinder',size='.007 .003',pos=f'{x} {y} .004',
                material='steel',contype='0',conaffinity='0')
    box(-1,0,.55,.06,5,2.65,'.66 .71 .72 1')
    box(-.96,0,.02,.03,5,.09)
    for j in range(-3,4):
        box(-.953,j*.66,.87,.04,.65,1.14,'.58 .76 .84 1')
        box(-.924,j*.66+.33,.87,.036,.032,1.18)
    for z in (.29,.96,1.45):
        box(-.92,0,z,.05,5,.034)
    for j in range(-2,3):
        box(-.72,j*.46,-.35,.42,.45,.8,'.32 .42 .48 1')
        for z in (-.09,-.34,-.59):
            box(-.5,j*.46,z,.025,.438,.24,'.52 .59 .61 1')
            box(-.475,j*.46,z+.06,.025,.18,.018)


def wood(m):
    t = m.texture('oak')
    y,x = np.mgrid[:512,:512]
    rng = np.random.default_rng(8)
    grain = x + 2*np.sin(y*.025 + x*.04) + .6*np.sin(y*.055+x*.12)
    v = 5*np.sin(grain*.55)+3*np.sin(grain*2)+rng.normal(0,3,x.shape)
    v += rng.normal(0,6,(1,8)).repeat(64,axis=1)
    v[:,::64] -= 22
    rgb = np.clip(v[:,:,None]+[192,148,99],0,255).astype(np.uint8)
    start = int(m.tex_adr[t.id])
    m.tex_data[start:start+rgb.size] = rgb.ravel()
