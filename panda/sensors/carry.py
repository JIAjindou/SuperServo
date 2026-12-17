"""Contact-based Panda pick, carry over a divider, and release."""
import sys
import time
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from reach import scene
from workshop import decorate, wood


def setup(xml, world):
    world.remove(world.find("site[@name='goal']"))
    xml.find('option').set('impratio', '10')
    xml.find('option').set('cone', 'elliptic')
    for name, pos, size, color in [
        ('table', '.49 0 .09', '.22 .36 .09', '.32 .41 .52 1'),
        ('wall', '.49 0 .25', '.19 .015 .07', '.94 .62 .16 1')]:
        ET.SubElement(world, 'geom', type='box', name=name, pos=pos, size=size, rgba=color)
    ET.SubElement(world, 'site', type='box', pos='.49 .2 .1802',
                  size='.064 .064 .0002', rgba='.12 .85 .44 1')
    cube = ET.SubElement(world, 'body', name='cube', pos='.49 -.2 .205')
    ET.SubElement(cube, 'freejoint')
    ET.SubElement(cube, 'geom', type='box', size='.025 .025 .025', mass='.06',
                  friction='1.5 .005 .001', rgba='.95 .12 .055 1')
    key = xml.find('keyframe/key')
    key.set('qpos', key.get('qpos') + ' .49 -.2 .205 1 0 0 0')
    decorate(xml, world)


def plan(m, speed=1, schedule=None):
    ik = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, ik, 0)
    mj.mj_forward(m, ik)
    site = ik.site('tcp')
    start = site.xpos.copy()
    rotation = site.xmat.reshape(3, 3).copy()
    jac = np.zeros((6, m.nv))
    J = jac[:, :7]
    commands = []
    for phase, (y, z, grip, seconds) in enumerate([
        (-.2,.39,255,1.3), (-.2,.205,255,1.3), (-.2,.205,255,.35),
        (-.2,.205,0,.65), (-.2,.435,0,1.6), (.2,.435,0,2.1),
        (.2,.208,0,1.6), (.2,.208,0,.3), (.2,.208,255,.6), (.2,.39,255,1.3),
        (.2,.39,255,.8)]):
        if phase in (0,1,4,5,6,9):
            seconds /= speed
        if schedule is not None:
            schedule.extend([phase]*round(seconds*50))
        end = np.array([.49, y, z])
        for u in np.linspace(0, 1, round(seconds*50)+1)[1:]:
            p = start + (end-start)*u*u*(3-2*u)
            for _ in range(3):
                mj.mj_forward(m, ik)
                rot = .5*np.cross(site.xmat.reshape(3,3).T, rotation.T).sum(axis=0)
                mj.mj_jacSite(m, ik, jac[:3], jac[3:], site.id)
                ik.qpos[:7] += J.T @ np.linalg.solve(J@J.T + 1e-5*np.eye(6), np.r_[p-site.xpos, rot])
            commands.append(np.r_[ik.qpos[:7], grip])
        start = end
    return commands


def play(m, d, commands, viewer=None, sample=None):
    mj.mj_resetDataKeyframe(m, d, 0)
    mj.mj_forward(m, d)
    start = time.perf_counter()
    wall = m.geom('wall').id
    hit = False
    cube = d.body('cube').xpos
    height = 0
    for command in commands:
        d.ctrl[:] = command
        for _ in range(round(.02/m.opt.timestep)):
            if sample:
                sample(d)
            d.qfrc_applied[:7] = d.qfrc_bias[:7]
            mj.mj_step(m, d)
            hit |= wall in d.contact.geom
            height = max(height, cube[2])
        if viewer:
            if not viewer.is_running():
                return
            viewer.sync()
            time.sleep(max(0, start+d.time-time.perf_counter()))
    print('peak', height, 'wall contact', hit, 'final', cube, flush=True)
    return not hit and height > .37 and np.linalg.norm(cube-[.49,.2,.205]) < .015


if __name__ == '__main__':
    model = scene(setup)
    wood(model)
    data = mj.MjData(model)
    commands = plan(model)
    if '--view' in sys.argv:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(model, data) as v:
            v.cam.lookat[:] = [.35, 0, .34]
            v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.48, 155, -28
            while v.is_running():
                if not play(model, data, commands, v):
                    break
    elif not play(model, data, commands):
        sys.exit(1)
