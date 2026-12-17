"""Relocate only the cube reset pose and the entire square socket in this process."""
import carry,scenarios
def install(scene):
    start,goal=scene['start'],scene['goal']
    original,configure=carry.setup,scenarios.configure
    scenarios.GOAL[:]=[goal[0]/1000,goal[1]/1000,.205]
    def setup(xml,world):
        original(xml,world)
        pos=f'{start[0]/1000} {start[1]/1000} .205'
        world.find("body[@name='cube']").set('pos',pos)
        key=xml.find('keyframe/key')
        key.set('qpos',' '.join(key.get('qpos').split()[:-7])+f' {pos} 1 0 0 0')
        site=world.find('site')
        assert site.get('pos')=='.49 .2 .1802'
        site.set('pos',f'{goal[0]/1000} {goal[1]/1000} .1802')
    def socket(world,task):
        assert task=='precision'
        configure(world,task)
        for axis in range(2):
            for sign in (-1,1):
                rim=world.find(f"geom[@name='rim{axis}_{sign}']")
                xy=list(goal)
                xy[axis]+=sign*30
                rim.set('pos',f'{xy[0]/1000} {xy[1]/1000} .184')
    carry.setup=setup
    scenarios.configure=socket

def check(model,scene):
    import numpy as np
    assert np.allclose(model.key_qpos[0,9:11],np.array(scene['start'])/1000)
    assert np.isclose(model.body('cube').mass[0],.06)
    assert np.isclose(model.geom('wall').pos[2]+model.geom('wall').size[2],.320)
    goal=np.array(scene['goal'])
    assert np.allclose(scenarios.GOAL[:2]*1000,goal)
    assert any(np.allclose(v[:2]*1000,goal) and np.allclose(model.site_size[i,:2],.026) for i,v in enumerate(model.site_pos))
    for axis in range(2):
        for sign in (-1,1):
            r=model.geom(f'rim{axis}_{sign}')
            assert abs((r.pos[axis]*1000-goal[axis])*sign-r.size[axis]*1000-26)<1e-6
            assert abs(r.pos[1-axis]*1000-goal[1-axis])<1e-6 and abs(r.pos[2]+r.size[2]-.188)<1e-9
