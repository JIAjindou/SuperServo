"""Apply only a static scene layout in the current recorder process, before model compilation."""
import carry,scenarios
def install(scene):
    start=scene['start']
    goal=scene['goal']
    top=scene['wall']/1000
    original=carry.setup
    scenarios.GOAL[:]=[goal[0]/1000,goal[1]/1000,.205]
    def setup(xml,world):
        original(xml,world)
        cube=world.find("body[@name='cube']")
        pos=f'{start[0]/1000} {start[1]/1000} .205'
        cube.set('pos',pos)
        key=xml.find('keyframe/key')
        key.set('qpos',' '.join(key.get('qpos').split()[:-7])+f' {pos} 1 0 0 0')
        site=world.find('site')
        assert site.get('pos')=='.49 .2 .1802'
        site.set('pos',f'{goal[0]/1000} {goal[1]/1000} .1802')
        wall=world.find("geom[@name='wall']")
        wall.set('pos',f'.49 0 {(top+.18)/2}')
        wall.set('size',f'.19 .015 {(top-.18)/2}')
        for g in world.findall('geom'):
            if g.get('material')=='steel' and g.get('pos','').endswith(' 0.306'):
                g.set('pos',' '.join(g.get('pos').split()[:2])+f' {top-.014}')
    carry.setup=setup
