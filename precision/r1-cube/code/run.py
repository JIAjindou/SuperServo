from collections import deque

import mujoco as mj
import numpy as np
from PIL import Image

from kin import ik
from scene import COLORS, REST, C, Y, Z, build, mix, permute, solved
from servo import DT, Arm


class Trial:
    def __init__(self, scramble, offset=0, rate=1, seed=None, limit_roll=None):
        if not 1 <= rate <= 10:
            raise ValueError("Invalid rate")
        self.rate = rate
        self.grip_rate = min(rate, 3.2)
        self.peak_speed = 0.0
        self.seed = seed
        self.rng = np.random.default_rng(seed)
        self.last_command = None
        self.history = deque(maxlen=25)
        self.camera_data = {}
        self.prev_v = None
        self.models = {f: build(f) for f in "UR"}
        self.state = mix(scramble)
        self.face = "U"
        self.m = self.models["U"]
        self.d = mj.MjData(self.m)
        self.ps = np.array(REST)
        self.roll = np.zeros(2)
        self.g = np.full(2, 0.045)
        self.d.qpos[16] += offset
        self.d.qpos[:16] = self.command()
        self.arms = [Arm(i, self.d.qpos[i * 8 : i * 8 + 8], rate) for i in range(2)]
        for arm in self.arms:
            arm.limit_roll = limit_roll
        self.holder = None
        self.hits = set()
        self.rs = {}
        self.paint()
        self.callback = None
        self.route = []
        self.current = -1
        self.steps = 0
        self.actual_margin = 10
        self.margin = 10
        self.zmin = 1.0
        self.placing = False
        self.placed = False
        self.pick = None
        self.release_height = None

    def paint(self):
        for k, key in enumerate(solved()):
            self.m.geom("s" + str(k)).rgba[:3] = (
                np.frombuffer(bytes.fromhex(COLORS[self.state[key]]), dtype="u1") / 255
            )
        mj.mj_forward(self.m, self.d)

    def view(self, name, depth=False):
        if self.face not in self.rs:
            self.rs[self.face] = mj.Renderer(self.m, 480, 720)
        r = self.rs[self.face]
        obs = self.seed is not None and name in ("head", "left_wrist", "right_wrist")
        data = self.d
        if obs and self.history:
            if self.face not in self.camera_data:
                self.camera_data[self.face] = mj.MjData(self.m)
            data = self.camera_data[self.face]
            data.qpos[:] = self.history[0]
            mj.mj_forward(self.m, data)
        r.update_scene(data, camera=name)
        if depth:
            r.enable_depth_rendering()
        a = r.render()
        r.disable_depth_rendering()
        if obs:
            # Repeatable RGB-D sample, independent of control noise and render frequency.
            gen = np.random.default_rng(
                [self.seed, self.steps, self.m.camera(name).id, int(depth)]
            )
            if depth:
                a += gen.standard_normal(a.shape, dtype=np.float32) * 0.001
                a[gen.random(a.shape, dtype=np.float32) < 0.01] = np.nan
            else:
                grain = gen.standard_normal(a.shape[:2], dtype=np.float32) * 2.0
                a = np.clip(a + grain[:, :, None], 0, 255).astype("uint8")
        return a

    def locate(self, xy=(0.32, 0)):
        depth = self.view("head", True)
        k = self.m.camera("head").id
        v, u = np.indices(depth.shape)
        f = 240 / np.tan(np.deg2rad(self.m.cam_fovy[k] / 2))
        points = (
            self.d.cam_xpos[k]
            + np.stack(
                [(u - 359.5) * depth / f, (239.5 - v) * depth / f, -depth], axis=-1
            )
            @ self.d.cam_xmat[k].reshape(3, 3).T
        )
        x, y, z = points.transpose(2, 0, 1)
        p = points[
            (abs(x - xy[0]) < 0.072)
            & (abs(y - xy[1]) < 0.072)
            & (abs(z - 0.066) < 0.0015)
        ]
        if len(p) < 200:
            raise ValueError("Insufficient depth")
        return np.r_[np.percentile(p[:, :2], [0.5, 99.5], axis=0).mean(0), 0.033]

    def command(self):
        return np.concatenate(
            [
                np.r_[ik(i, self.ps[i], self.roll[i]), self.g[i], -self.g[i]]
                for i in [0, 1]
            ]
        )

    def prepare(self, actions):
        """Preflight every joint sample and retain the same Cartesian references for display."""
        self.route = []
        self.durations = []
        self.current = -1
        poses = np.column_stack((self.ps, self.roll))
        holder = self.holder
        groups = []
        for move in actions:
            group = []

            def append(i, p=None, g=None, roll=None, t=0.6, group=group):
                end = poses[i].copy()
                if p is not None:
                    end[:3] = p
                if roll is not None:
                    end[3] = roll
                arm = self.arms[i]
                plan = list(arm.compile(poses[i], end, t)) if g is None else []
                if plan:
                    q = np.array([v[0] for v in plan])
                    bounds = arm.m.jnt_range[:6]
                    if np.any(q <= bounds[:, 0]) or np.any(q >= bounds[:, 1]):
                        raise ValueError("Route reaches a joint limit")
                    path = np.array([*arm.path, end])
                else:
                    path = np.array([end, end])
                poses[i] = end
                group.append(len(self.route))
                self.durations.append(arm.nominal_duration if plan else 0.0)
                self.route.append((i, path, g, plan))

            if move == "Place":
                if holder is None or self.pick is None:
                    raise ValueError("Pick up first")
                if holder == 1:
                    pt = C + 0.012 * Z - 0.014 * Y
                    append(0, pt + 0.052 * Z)
                    append(0, pt)
                    append(0, g=0.031)
                    append(1, g=0.045)
                    append(1, poses[1, :3] + 0.052 * Y)
                append(1, REST[1])
                append(0, self.pick + 0.067 * Z, t=1.45)
                append(0, self.pick + 0.0005 * Z, t=1.0)
                append(0, g=0.045)
                append(0, self.pick + 0.067 * Z)
                append(0, REST[0], t=1.2)
                holder = None
            elif move == "Lift":
                pt = self.locate() + 0.012 * Z - 0.014 * Y
                append(0, pt + 0.067 * Z, t=1.2)
                append(0, pt)
                append(0, g=0.031)
                append(0, C + 0.012 * Z - 0.014 * Y, t=1.45)
                holder = 0
            else:
                i = "UR".index(move[0])
                ax = [Z, Y]
                if holder == i:
                    j = 1 - i
                    pt = C + 0.012 * ax[j] - 0.014 * ax[i]
                    append(j, pt + 0.052 * ax[j])
                    append(j, pt)
                    append(j, g=0.031)
                    append(i, g=0.045)
                    append(i, poses[i, :3] + 0.052 * ax[i])
                    holder = j
                append(i, C + 0.068 * ax[i])
                append(i, C + 0.023 * ax[i])
                append(i, g=0.031)
                append(i, roll=np.pi / 2 * (1 if len(move) == 1 else -1), t=1.25)
                append(i, g=0.045)
                append(i, C + 0.068 * ax[i])
                append(i, roll=0, t=1.0)
            groups.append(group)
        return groups

    def execute(self, group):
        for index in group:
            self.current = index
            i, path, g, plan = self.route[index]
            self.move(i, g, plan, path[-1])

    def move(self, i, g, plan=None, end=None):
        servo = self.arms[i]
        if g is not None:
            plan = [servo.ref] * round(135 / self.grip_rate)
        if end is None:
            end = np.r_[self.ps[i], self.roll[i]]
        for frame_index, ref in enumerate(plan):
            if g is not None:
                self.g[i] += np.clip(
                    g - self.g[i],
                    -0.014 * DT * self.grip_rate / 0.19,
                    0.014 * DT * self.grip_rate / 0.19,
                )
            servo.ref = ref
            d, m = self.d, self.m
            q = np.concatenate(
                [
                    np.r_[a.ref[0], self.g[j], -self.g[j]]
                    for j, a in enumerate(self.arms)
                ]
            )
            margin = (
                np.minimum(q - m.jnt_range[:16, 0], m.jnt_range[:16, 1] - q)
                .reshape(2, 8)[:, :6]
                .min()
            )
            if margin <= 0:
                raise ValueError((i, self.ps, q))
            self.margin = min(margin, self.margin)
            q_meas = d.qpos[:16].copy()
            if self.seed is not None:
                q_meas += self.rng.normal(0, 0.00003, 16)
            for j, a in enumerate(self.arms):
                sl = slice(j * 8, j * 8 + 8)
                d.ctrl[sl] = np.r_[
                    a.command(
                        q_meas[sl],
                        self.prev_v[sl]
                        if self.prev_v is not None
                        else d.qvel[sl].copy(),
                    ),
                    self.g[j],
                    -self.g[j],
                ]
            if self.seed is not None:
                self.history.append(d.qpos.copy())
                queued = d.ctrl.copy()
                if self.last_command is not None:
                    d.ctrl[:] = self.last_command
                self.last_command = queued
                for j, a in enumerate(self.arms):
                    a.tau = d.ctrl[j * 8 : j * 8 + 6].copy()
            d.qfrc_applied[-1] = -0.007 * np.sin(4 * d.qpos[-1])
            mj.mj_step(m, d, nstep=6)
            self.peak_speed = max(
                self.peak_speed,
                float(
                    (
                        np.abs(d.qvel[:16].reshape(2, 8))
                        / np.r_[self.arms[0].speed, 0.25, 0.25]
                    ).max()
                ),
            )
            limits = m.jnt_range[:16]
            self.actual_margin = min(
                self.actual_margin,
                np.minimum(d.qpos[:16] - limits[:, 0], limits[:, 1] - d.qpos[:16])
                .reshape(2, 8)[:, :6]
                .min(),
            )
            self.prev_v = d.qvel[:16].copy()
            if self.seed is not None:
                self.prev_v += self.rng.normal(0, 0.001, 16)
            for j, a in enumerate(self.arms):
                a.observe(self.prev_v[j * 8 : j * 8 + 8])
            if self.holder is not None and not self.placing:
                self.zmin = min(self.zmin, d.qpos[18])
            for a1, a2 in d.contact.geom:
                names = [m.body(m.geom_bodyid[j]).name for j in (a1, a2)]
                if "core" in names or "layer" in names:
                    continue
                self.hits.add(tuple(names))
            self.steps += 1
            self.progress = frame_index + 1
            if self.callback and (self.steps % 40 == 0 or frame_index + 1 == len(plan)):
                self.callback()
        self.ps[i] = end[:3]
        self.roll[i] = end[3]

    def trace(self, label):
        print(
            label,
            self.d.time,
            self.d.qpos[16:19].round(5),
            self.d.qpos[19:23].round(4),
            round(np.degrees(self.d.qpos[-1]), 2),
            self.hits,
            flush=True,
        )

    def lift(self, group=None):
        group = group or self.prepare(["Lift"])[0]
        for k in group:
            arm, path, grip, _ = self.route[k]
            if arm == 0 and grip is not None:
                self.pick = path[-1, :3].copy() if grip == 0.031 else None
        self.execute(group)
        # Grip is a candidate from the command and encoder aperture, never a contact flag.
        jaw = self.arms[0].h.qpos
        if (
            self.pick is not None
            and jaw[6] - jaw[7] > 0.063
            and self.ps[0, 2] - self.pick[2] > 0.05
        ):
            self.holder = 0
        self.trace("route")

    def place(self, group=None):
        self.placing = True
        for idx in group or self.prepare(["Place"])[0]:
            i, _, g, _ = self.route[idx]
            if i == 0 and g == 0.045:
                self.release_height = float(self.d.qpos[18])
            self.execute([idx])
        self.holder = None
        self.placing = False
        self.placed = True
        self.trace("table")

    def table_ok(self):
        # Audit only. None of these measurements are passed to the controller.
        return bool(
            self.placed
            and self.release_height is not None
            and 0.031 < self.release_height < 0.036
            and np.linalg.norm(self.d.qpos[16:18] - [0.32, 0]) < 0.01
            and abs(self.d.qpos[18] - 0.033) < 0.001
            and np.linalg.norm(self.d.qvel[16:19]) < 0.002
            and np.linalg.norm(self.d.qvel[19:22]) < 0.02
            and abs(self.d.qpos[-1]) < 0.02
            and np.all(self.d.qpos[[6, 14]] > 0.043)
            and np.all(self.d.qpos[[7, 15]] < -0.043)
            and np.max(abs(self.d.site_xpos - REST)) < 0.002
        )

    def turn(self, move, group=None):
        group = group or self.prepare([move])[0]
        i = "UR".index(move[0])
        old = self.d
        self.face = move[0]
        self.m = self.models[self.face]
        self.d = mj.MjData(self.m)
        self.d.qpos[:] = old.qpos
        self.d.qvel[:] = old.qvel
        self.d.time = old.time
        self.paint()
        self.execute(group)
        self.holder = 1 - i
        self.trace("clear")
        angle = np.degrees(self.d.qpos[-1])
        n = round(angle / 90)
        if abs(angle - 90 * n) > 6 or abs(self.d.qvel[-1]) > 0.1 or abs(n) > 1:
            raise ValueError("unindexed layer")
        if n:
            self.state = permute(self.state, self.face + ("'" if n > 0 else ""))
        self.d.qpos[-1] = self.d.qvel[-1] = 0
        self.paint()
        return angle

    def close(self):
        for r in self.rs.values():
            r.close()


if __name__ == "__main__":
    s = Trial(["U", "R'"])
    try:
        for name in ["head", "right_wrist", "side", "left_wrist"]:
            Image.fromarray(s.view(name)).save("/tmp/" + name + ".png")
        s.lift()
        for move in ["R", "U'"]:
            s.turn(move)
        print("solved", s.state == solved(), s.margin, s.zmin)
    finally:
        s.close()
