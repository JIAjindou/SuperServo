"""R1 Lite adaptation of the bottle-cap ROUTE. Only encoders enter the feedback loop."""

import sys

import numpy as np

from kin import ik
from scene import BASE, ET, add, arm, mj

for name in ("bottle-cap/code", "conveyor-bin/code", "conveyor-bin/code/payload-route"):
    sys.path.append(str(BASE.parents[1] / name))
from cap_route import DT, Row, references
from cap_route import parse as parse_rows
from observer import NDO

__all__ = ["DT", "Arm", "parse_rows"]


class Arm:
    def __init__(self, i, q, rate=1):
        self.rate = rate
        self.limit_roll = None
        self.i = i
        xml = ET.Element("mujoco")
        add(xml, "compiler", angle="radian", balanceinertia="true")
        add(xml, "asset")
        add(xml, "actuator")
        w = add(xml, "worldbody")
        arm(xml, w, i, nominal=True)
        self.m = m = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
        self.h = mj.MjData(m)
        self.h.qpos[:] = q
        self.planner = mj.MjData(m)
        self.mass = np.empty((8, 8))
        self.jac = np.zeros((6, 8))
        self.dj = self.jac.copy()
        self.obs = NDO(DT, np.zeros(7))
        self.ref = (q[:6].copy(), np.zeros(6), np.zeros(6))
        self.axis = np.array([0, -1, 0] if i else [0, 0, -1])
        self.speed = np.array([10.472, 12.5664, 10.472, 32.9867, 32.9867, 32.9867])
        self.M7 = np.eye(7)

    def compile(self, start, end, t, rows=None):
        m, h = self.m, self.planner
        p, a = start[:3], start[3]
        dist = np.linalg.norm(end[:3] - p)
        duration = (
            np.ceil(
                500
                * max(
                    0.65 * t, 6.32 * dist, np.sqrt(3.9 * dist), abs(end[3] - a) * 0.64
                )
            )
            / 500
        )
        row = Row(tuple(end[:3] * 1000), end[3], duration, "stop")
        rows = rows or [row]
        duration = sum(round(r.seconds / DT) for r in rows) * DT
        self.nominal_duration = duration
        rate = self.rate
        if self.limit_roll is not None and any(
            abs(r.yaw - start[3]) > 1e-6 for r in rows
        ):
            rate = min(rate, self.limit_roll)
        self.path = []
        next_sample = 0.0
        previous = None
        for k, (_, xyz, v, acc, roll, w, alpha, _) in enumerate(
            references(start, rows, 255)
        ):
            if next_sample >= round(duration / DT) - 1e-8:
                break
            row = (xyz, v, acc, roll, w, alpha)
            if k + 1e-8 < next_sample:
                previous = row
                continue
            if k - next_sample > 1e-8:
                frac = k - next_sample
                xyz, v, acc, roll, w, alpha = [
                    r + (p - r) * frac for r, p in zip(row, previous, strict=True)
                ]
            next_sample += rate
            previous = row
            v, w = v * rate, w * rate
            acc, alpha = acc * rate**2, alpha * rate**2
            q = ik(self.i, xyz, roll)
            h.qpos[:6] = q
            mj.mj_forward(m, h)
            if np.linalg.norm(h.site_xpos[0] - xyz) > 1e-6:
                raise ValueError("TCP residual")
            mj.mj_jacSite(m, h, self.jac[:3], self.jac[3:], 0)
            J = self.jac[:, :6]
            dq = np.linalg.solve(J, np.r_[v, self.axis * w])
            if np.any(abs(dq) > self.speed):
                raise ValueError("Speed limit")
            h.qvel[:6] = dq
            mj.mj_forward(m, h)
            mj.mj_jacDot(
                m, h, self.dj[:3], self.dj[3:], h.site_xpos[0], m.site_bodyid[0]
            )
            ddq = np.linalg.solve(
                J, np.r_[acc, self.axis * alpha] - self.dj[:, :6] @ dq
            )
            self.path.append((*xyz, roll))
            yield q, dq, ddq

    def command(self, q, v):
        h, m = self.h, self.m
        h.qpos[:] = q
        h.qvel[:] = v
        mj.mj_forward(m, h)
        mj.mj_fullM(m, h, self.mass)
        qr, dq, ddq = self.ref
        self.bias = h.qfrc_bias[:6].copy()
        self.M7[:6, :6] = self.mass[:6, :6]
        acc = ddq + 1600 * (qr - q[:6]) + 80 * (dq - v[:6])
        self.tau = np.clip(
            self.mass[:6, :6] @ acc + self.bias - self.obs.estimate[:6],
            *m.actuator_forcerange[:6].T,
        )
        return self.tau

    def observe(self, v):
        # Keep the original 7-axis NDO unchanged. Decoupled dummy axis has zero input.
        self.obs.update(
            self.M7, np.append(v[:6], 0.0), np.append(self.tau - self.bias, 0.0)
        )
