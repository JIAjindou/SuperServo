import numpy as np
from numpy import arccos, arctan2, hypot, pi

H = 0.10
TCP = 0.08165 + 0.03689 + 0.033


def ik(i, p, roll=0):
    x, y, z = p
    y -= 0.335 if i else -0.335
    z -= H + 0.1353
    if i:
        y += TCP + 0.022503
    else:
        z += TCP + 0.022503
    a, b = 0.3, hypot(0.1747, 0.075485)
    yaw = arctan2(y, x) - np.arcsin(-0.00000057 / hypot(x, y))
    r = hypot(x, y) - (0.08 if i else 0)
    z += 0.08 if not i else 0
    d = hypot(r, z)
    if d >= a + b or d <= a - b:
        raise ValueError(p)
    alpha = arctan2(z, r)
    shoulder = pi - alpha - arccos((d * d + a * a - b * b) / (2 * d * a))
    bend = (
        arctan2(0.075485, 0.1747)
        - alpha
        + arccos((d * d + b * b - a * a) / (2 * d * b))
    )
    return np.array(
        [
            yaw,
            shoulder,
            bend - shoulder,
            (0 if i else pi / 2) - bend,
            -pi / 2 - yaw if i else 0,
            (0 if i else yaw - pi / 2) + roll,
        ]
    )
