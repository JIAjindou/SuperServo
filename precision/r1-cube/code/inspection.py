"""Physical wrist scans with the idle tool serving as the camera."""

import numpy as np

from scene import C, Y, Z
from servo import Row


def scan(s, capture=None):
    if s.holder is None or s.placed:
        raise ValueError("Pick up first")

    def move(i, theta=0.0, sec=1.0, p=None):
        a = s.arms[i]
        start = np.r_[s.ps[i], s.roll[i]]
        end = np.r_[s.ps[i] if p is None else p, np.radians(theta)]
        t = max(sec, 6.4 * np.linalg.norm(end[:3] - start[:3]))
        plan = list(
            a.compile(start, end, t, [Row(tuple(end[:3] * 1000), end[3], t, "stop")])
        )
        q = np.array([r[0] for r in plan])
        low, hi = a.m.jnt_range[:6].T
        if np.any(q <= low) or np.any(q >= hi):
            raise ValueError("Scan joint limit")
        s.route = [(i, np.array([*a.path, end]), None, plan)]
        s.execute([0])

    def swap():
        i = s.holder
        j = 1 - i
        axes = [Z, Y]
        pt = C + 0.012 * axes[j] - 0.014 * axes[i]
        move(j, p=pt + 0.052 * axes[j])
        move(j, p=pt)
        s.move(j, g=0.031)
        s.move(i, g=0.045)
        move(i, p=s.ps[i] + 0.052 * axes[i])
        s.holder = j

    def see(label):
        move(s.holder, np.degrees(s.roll[s.holder]), 0.5)
        if capture:
            capture(label, ["left_wrist", "right_wrist"][s.holder])

    def sides():
        move(1, p=C + 0.078 * Y)
        see("R")
        for a, n, t in [(-78, "F", 2.4), (78, "B", 4.8), (180, "L", 2.4)]:
            move(0, a, t)
            see(n)
        move(0, 0, 4.8)

    def below():
        move(0, p=C + 0.095 * Z)
        see("U")
        move(1, 148, 4)
        see("D")
        move(1, 0, 4)

    if s.holder == 0:
        sides()
        swap()
        below()
    else:
        below()
        swap()
        sides()
    swap()
    free = 1 - s.holder
    move(free, p=C + 0.068 * [Z, Y][free])
    move(free, p=C + 0.068 * [Z, Y][free], sec=0.55)
