"""XYZ + unwrapped world-Z yaw. The servo has no scene model or object inputs."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
import reach
from compare import controllers
from observer import NDO
from route import Point, optimize

DT = 0.002
Z = np.array([0.0, 0.0, 1.0])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@dataclass(frozen=True)
class Row:
    xyz: tuple
    yaw: float
    seconds: float
    action: str


def parse(text):
    rows = []
    for line in text.splitlines():
        fields = line.split()
        if not fields:
            continue
        if len(fields) != 6 or fields[-1] not in ("pass", "stop", "close", "open"):
            raise ValueError("Use X Y Z yaw_deg seconds pass/stop/close/open")
        x, y, z, a, t = map(float, fields[:5])
        if not np.isfinite([x, y, z, a, t]).all() or not 0.2 <= t <= 10 or abs(a) > 720:
            raise ValueError("Check angle or duration")
        rows.append(Row((x, y, z), np.deg2rad(a), t, fields[-1]))
    if not 1 <= len(rows) <= 64:
        raise ValueError("Enter 1 to 64 waypoints")
    return rows


def references(start, rows, opening):
    # Reuse the minimum-jerk solver. Yaw has its own cost and shared knot times.
    zero = np.zeros(3)
    xyz = optimize((start[:3], zero, zero), [Point(r.xyz, r.seconds, r.action) for r in rows], DT)
    angles = optimize(
        (Z * start[3] * 0.05, zero, zero),
        [Point((0, 0, r.yaw * 50), r.seconds, r.action) for r in rows],
        DT,
    )
    for i, (r, part, rot) in enumerate(zip(rows, xyz, angles), 1):
        for k in range(round(part.T / DT)):
            t = k * DT
            p, v, a = part.at(t)
            yaw, w, alpha = [x[2] / 0.05 for x in rot.at(t)]
            if (
                np.linalg.norm(v) > 0.301
                or np.linalg.norm(a) > 1.501
                or abs(w) > 3
                or abs(alpha) > 10
            ):
                raise ValueError(f"Row {i} too fast. Increase seconds.")
            yield i, p, v, a, yaw, w, alpha, opening
        if r.action in ("open", "close"):
            opening = 255 if r.action == "open" else 0
            for _ in range(350):
                yield i, part.goal, zero, zero, r.yaw, 0, 0, opening
    for _ in range(350):
        yield len(rows), xyz[-1].goal, zero, zero, rows[-1].yaw, 0, 0, opening


class Robot:
    def __init__(self, enc, base):
        self.base = base
        self.m = m = controllers(reach.scene())["CTC"]
        self.model = mj.MjData(m)
        q, v = enc
        self.obs = NDO(DT, v[:7])
        self.model.qpos[:] = q
        mj.mj_forward(m, self.model)
        self.R0 = self.model.site("tcp").xmat.reshape(3, 3).copy()
        self.start = np.r_[self.model.site("tcp").xpos + self.base, 0.0]
        self.opening = 255
        self.mass = np.empty((9, 9))

    def compile(self, rows, q):
        m = self.m
        ik = mj.MjData(m)
        ik.qpos[:] = q
        jac = np.zeros((6, 9))
        dj = np.zeros_like(jac)
        site = ik.site("tcp")
        plan = []
        for ref in references(self.start, rows, self.opening):
            i, p, v, a, yaw, w, alpha, _opening = ref
            R = rz(yaw) @ self.R0
            for _ in range(4):
                mj.mj_forward(m, ik)
                mj.mj_jacSite(m, ik, jac[:3], jac[3:], site.id)
                dp = p - self.base - site.xpos
                rot = 0.5 * np.cross(site.xmat.reshape(3, 3).T, R.T).sum(axis=0)
                inv = np.linalg.pinv(jac[:, :7])
                if np.linalg.norm(dp) < 1e-7 and np.linalg.norm(rot) < 1e-7:
                    break
                ik.qpos[:7] += inv @ np.r_[dp, rot]
            else:
                raise ValueError(f"Row {i} IK failed")
            if (
                np.any(ik.qpos[:7] < m.jnt_range[:7, 0])
                or np.any(ik.qpos[:7] > m.jnt_range[:7, 1])
                or np.linalg.norm(R - site.xmat.reshape(3, 3)) > 0.0001
            ):
                raise ValueError(f"Row {i} reaches a joint limit. Adjust the approach yaw.")
            dq = inv @ np.r_[v, Z * w]
            if np.any(abs(dq) > [2.175] * 4 + [2.61] * 3):
                raise ValueError(f"Row {i} exceeds joint speed. Increase seconds.")
            ik.qvel[:7] = dq
            mj.mj_forward(m, ik)
            mj.mj_jacDot(m, ik, dj[:3], dj[3:], site.xpos, m.body("hand").id)
            ddq = inv @ (np.r_[a, Z * alpha] - dj[:, :7] @ dq)
            plan.append((ref, ik.qpos[:7].copy(), dq, ddq))
        return plan

    def command(self, enc, sample):
        (q, v), (ref, qr, dq, ddq) = enc, sample
        m, h = self.m, self.model
        h.qpos[:], h.qvel[:] = q, v
        mj.mj_forward(m, h)
        mj.mj_fullM(m, h, self.mass)
        self.bias = h.qfrc_bias[:7].copy()
        acc = ddq + 1600 * (qr - q[:7]) + 80 * (dq - v[:7])
        tau = self.mass[:7, :7] @ acc + self.bias + m.dof_damping[:7] * v[:7] - self.obs.estimate
        self.tau = np.clip(tau, *m.actuator_forcerange[:7].T)
        self.opening = ref[-1]
        self.start = np.r_[ref[1], ref[4]]
        return self.tau, self.opening

    def observe(self, enc):
        v = enc[1][:7]
        self.obs.update(self.mass[:7, :7], v, self.tau - self.bias - self.m.dof_damping[:7] * v)
