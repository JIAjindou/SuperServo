"""Panda reaching benchmark. Distances in metres internally."""
import argparse
import csv
import itertools
import time
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent


def scene(configure=None):
    folder = ROOT.parent / 'models/franka_emika_panda'
    xml = ET.parse(folder / 'panda.xml').getroot()
    xml.find('compiler').attrib.pop('meshdir')
    assets = {p.name: p.read_bytes() for p in (folder / 'assets').iterdir() if p.is_file()}
    hand = xml.find(".//body[@name='hand']")
    ET.SubElement(hand, 'site', name='tcp', pos='0 0 .1034', size='.006', rgba='0 1 1 1')
    world = xml.find('worldbody')
    ET.SubElement(world, 'site', name='goal', size='.009', rgba='1 .2 .05 .8')
    ET.SubElement(world, 'geom', type='plane', size='2 2 .01', rgba='.2 .25 .3 1',
                  contype='0', conaffinity='0')
    ET.SubElement(world, 'camera', name='overview', pos='1.3 -1.2 1.2',
                  xyaxes='1.2 .95 0 -.95 1.2 2.6')
    if configure:
        configure(xml, world)
    return mj.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'), assets)


def decide(obs, limit):
    delta = obs['goal'] - obs['tcp']
    return delta * min(1., limit / max(np.linalg.norm(delta), 1e-12))


def episode(m, hz, step_mm, kd_scale, offset, viewer=None, policy=decide, data=None):
    d = data if data is not None else mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key('home').id)
    m.actuator_biasprm[:7, 2] = -m.actuator_gainprm[:7, 0] * .1 * kd_scale
    mj.mj_forward(m, d)
    tcp = d.site('tcp').xpos
    goal = tcp.copy() + offset
    m.site('goal').pos[:] = goal
    dt = m.opt.timestep
    period = round(1 / (hz * dt))
    jac = np.zeros((3, m.nv))
    J = jac[:, :7]
    low, high = m.actuator_ctrlrange[:7].T
    calls = held = 0
    path = squared = 0.
    start = time.perf_counter()
    for i in range(round(8 / dt)):
        if i % period == 0:
            delta = policy(dict(tcp=tcp.copy(), goal=goal.copy()), step_mm / 1000)
            ref = tcp + delta
            mj.mj_jacSite(m, d, jac, None, m.site('tcp').id)
            dq = J.T @ np.linalg.solve(J @ J.T + .001 * np.eye(3), delta)
            d.ctrl[:7] = np.clip(d.qpos[:7] + dq, low, high)
            calls += 1
        prev = tcp.copy()
        d.qfrc_applied[:7] = d.qfrc_bias[:7]
        mj.mj_step(m, d)
        mj.mj_forward(m, d)
        path += np.linalg.norm(tcp - prev)
        squared += np.sum((tcp - ref)**2)
        error = np.linalg.norm(tcp - goal)
        held = held + 1 if error <= .005 else 0
        if viewer and i % 8 == 0:
            if not viewer.is_running():
                return
            viewer.sync()
            time.sleep(max(0, start + d.time - time.perf_counter()))
        if held >= round(.2 / dt):
            break
    return dict(hz=hz, step_mm=step_mm, kd_scale=kd_scale,
                success=int(held >= round(.2 / dt)), calls=calls, elapsed_s=round(d.time, 3),
                path_mm=round(path * 1000, 3), final_mm=round(error * 1000, 3),
                tracking_rmse_mm=round(np.sqrt(squared / (i+1)) * 1000, 3))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--view', action='store_true')
    parser.add_argument('--sweep', action='store_true')
    parser.add_argument('--targets', type=int, default=10)
    parser.add_argument('--seed', type=int, default=42)
    args = parser.parse_args()
    if args.targets < 1 or (args.view and args.sweep):
        parser.error('Use positive targets and choose either view or sweep.')
    m = scene()
    rng = np.random.default_rng(args.seed)
    offsets = rng.normal(size=(args.targets, 3))
    offsets *= .15 / np.linalg.norm(offsets, axis=1, keepdims=True)
    if args.view:
        import mujoco.viewer
        data = mj.MjData(m)
        with mujoco.viewer.launch_passive(m, data) as v:
            v.cam.lookat[:] = [.35, 0, .4]
            v.cam.distance = 1.5
            for offset in offsets:
                if not v.is_running():
                    break
                print(episode(m, 5, 20, 1, offset, v, data=data))
        return
    if not args.sweep:
        print(episode(m, 5, 20, 1, offsets[0]))
        return
    out = ROOT / 'results'
    out.mkdir(exist_ok=True)
    rows = []
    for params in itertools.product([2, 5, 10, 20], [10, 30], [.5, 1, 2]):
        for n, offset in enumerate(offsets):
            rows.append(dict(seed=args.seed, target=n, dx=offset[0], dy=offset[1],
                             dz=offset[2], **episode(m, *params, offset)))
    with (out / f'reach_{args.seed}_{args.targets}.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    print(len(rows), 'episodes,', sum(r['success'] for r in rows), 'successes')


if __name__ == '__main__':
    main()
