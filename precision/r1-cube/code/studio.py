"""Procedural set dressing for the green-screen workstation."""

from itertools import pairwise
from pathlib import Path
from xml.etree.ElementTree import SubElement

import numpy as np
from PIL import Image


def vec(x):
    return " ".join(map(str, x))


def add(parent, tag, **kw):
    return SubElement(parent, tag, {k: str(v) for k, v in kw.items()})


def textures():
    rng = np.random.default_rng(240)
    v, u = np.mgrid[0:1024, 0:1024] / 1024

    def save(name, c, f):
        a = np.clip(np.array(c) * f[:, :, None], 0, 255).astype("uint8")
        Image.fromarray(a).save(Path(__file__).with_name(name + ".png"))

    f = 1 + 0.014 * rng.normal(size=u.shape)
    for _ in range(27):
        x = (
            u
            - rng.random()
            + 0.018 * np.sin(v * rng.uniform(2, 7) + rng.random() * 10)
            + v * rng.uniform(-0.05, 0.05)
        )
        w = rng.uniform(0.004, 0.037)
        f += 0.115 * np.exp(-((x / w) ** 2)) * np.sin(x / w * 1.6)
    save("curtain", [16, 141, 83], f * (0.81 + 0.22 * v + 0.14 * np.sin(6 * u + v)))
    f = (
        1
        + 0.015 * rng.normal(size=u.shape)
        + 0.007 * np.cos(1210 * u)
        + 0.008 * np.sin(1100 * v)
    )
    for _ in range(16):
        x = u - rng.random() + 0.04 * np.cos(6 * v + rng.uniform(0, 6))
        f += (
            0.05
            * np.sin(x * 95)
            * np.exp(-((x / 0.023) ** 2) - ((v - rng.random()) / 0.15) ** 2)
        )
    save("linen", [219, 219, 205], f)


def decor(xml, w):
    for n in ["curtain", "linen"]:
        path = Path(__file__).with_name(n + ".png")
        if not path.exists():
            textures()
        a = xml.find("asset")
        add(a, "texture", type="2d", file=path, name=n)
        add(a, "material", name=n, texture=n, specular=0.06, shininess=0.18)

    def shape(pos, size, color, kind="box", **kw):
        return add(
            w,
            "geom",
            type=kind,
            pos=vec(pos),
            size=vec(size),
            rgba=color + " 1",
            contype=0,
            conaffinity=0,
            **kw,
        )

    dark = ".105 .116 .13"
    metal = ".41 .42 .45"
    for x in [0.12, 0.65]:
        for y in [-0.63, 0.63]:
            shape([x, y, -0.4], [0.022, 0.022, 0.35], dark)
    shape([0.39, 0, -0.86], [2, 2, 0.05], ".26 .33 .39")
    shape([-0.56, 0, 0.22], [0.014, 1.4, 1.25], "1 1 1", material="curtain")
    shape([0.14, -0.81, 0.1], [1.05, 0.012, 1.28], "1 1 1", material="curtain")
    shape([0.693, 0, -0.07], [0.005, 0.681, 0.073], "1 1 1", material="linen")
    for y in [-0.68, 0.68]:
        shape([0.39, y, -0.09], [0.305, 0.004, 0.09], "1 1 1", material="linen")
    for y in [-0.36, 0.36]:
        shape([0.105, y, 0.006], [0.035, 0.012, 0.005], dark)
        shape([0.071, y, -0.033], [0.006, 0.012, 0.041], dark)
        shape([0.102, y, -0.073], [0.034, 0.012, 0.005], dark)
        shape([0.126, y, -0.083], [0.004, 0.032], metal, "cylinder")
        shape([0.126, y, -0.116], [0.009, 0.016], dark, "cylinder")
    shape([0, 0, -0.37], [0.082, 0.098, 0.39], dark)
    for y in [-0.052, 0.052]:
        shape(
            [0.051, y, 0.60],
            [0.013, 0.006],
            ".03 .04 .055",
            "cylinder",
            euler="0 1.5708 0",
        )
    for y in [-0.23, 0.23]:
        shape([0, y, 0.102], [0.039, 0.064, 0.002], metal)
        for x in [-0.03, 0.03]:
            for dy in [-0.048, 0.048]:
                shape([x, y + dy, 0.105], [0.004, 0.002], dark, "cylinder")


def detail(b, k):
    def line(p, q, r, c=".065 .076 .09"):
        add(
            b,
            "geom",
            type="capsule",
            fromto=vec([*p, *q]),
            size=r,
            rgba=c + " 1",
            mass=0,
            contype=0,
            conaffinity=0,
        )

    if k == 7:
        t = np.linspace(0, np.pi, 17)
        pts = np.c_[
            -0.049 + 0.025 * np.cos(t),
            0.009 + 0.008 * np.sin(t),
            0.075 + 0.036 * np.sin(t),
        ]
        for p, q in pairwise(pts):
            line(p, q, 0.0026)
        line(pts[-1], [-0.072, 0.009, 0.017], 0.0026)
        line([-0.024, -0.002, 0.075], [-0.018, -0.002, 0.075], 0.006)
        line([-0.024, 0.018, 0.075], [-0.018, 0.018, 0.075], 0.006)
    if k == 2:
        line([-0.24, -0.073, 0], [-0.055, -0.073, 0], 0.008)
        for x in [-0.30, 0]:
            line([x, -0.071, 0], [x, -0.074, 0], 0.026)
            for a in np.arange(6) * np.pi / 3:
                u = x + 0.019 * np.cos(a)
                v = 0.019 * np.sin(a)
                line([u, -0.074, v], [u, -0.075, v], 0.0023, ".52 .54 .57")


if __name__ == "__main__":
    textures()


def hardware(b, k):
    def cyl(p, axis, r, l, mat="graphite"):
        add(
            b,
            "geom",
            type="cylinder",
            pos=vec(p),
            size=vec([r, l]),
            zaxis=vec(axis),
            material=mat,
            mass=0,
            contype=0,
            conaffinity=0,
        )

    def hub(p, axis, r):
        p = np.asarray(p)
        n = np.asarray(axis)
        u = np.roll(n, 1)
        v = np.roll(n, 2)
        cyl(p, n, r, 0.0016)
        cyl(p + n * 0.002, n, r * 0.74, 0.0008, "satin")
        cyl(p + n * 0.003, n, r * 0.36, 0.0005)
        for a in np.arange(6) * np.pi / 3:
            pt = p + 0.84 * r * (np.cos(a) * u + np.sin(a) * v) + n * 0.0018
            cyl(pt, n, 0.00165, 0.0008, "satin")
            cyl(pt + 0.0008 * n, n, 0.00086, 0.0003)

    if k == 0:
        hub([0, 0, 0.085], [0, 0, 1], 0.042)
    if k == 1:
        cyl([0, 0, 0.017], [0, 0, 1], 0.04, 0.003)
    if k == 2:
        hub([0, 0.011, 0], [0, 1, 0], 0.033)
        hub([-0.30, 0, 0], [0, 1, 0], 0.029)
        for y in [-0.061, 0.0002]:
            add(
                b,
                "geom",
                type="box",
                pos=vec([-0.18, y, 0.006]),
                size=".075 .0015 .0155",
                material="graphite",
                mass=0,
                contype=0,
                conaffinity=0,
            )
    if k == 3:
        hub([0.1747, 0.001, 0.0755], [0, 1, 0], 0.029)
        hub([0.1747, -0.058, 0.0755], [0, -1, 0], 0.029)
    if k == 4:
        hub([0.08, -0.0315, 0.091], [0, 0, 1], 0.028)
    if k == 5:
        cyl([0, 0, -0.012], [0, 0, 1], 0.029, 0.003)
    if k == 7:
        cyl([-0.064, 0, 0], [1, 0, 0], 0.0305, 0.002, "satin")
        for y in [-0.002, 0.018]:
            cyl([-0.019, y, 0.075], [1, 0, 0], 0.007, 0.002)
            cyl([-0.0168, y, 0.075], [1, 0, 0], 0.004, 0.0007, "glass")
        for i in range(6):
            cyl([-0.019, 0.005 + i * 0.0014, 0.082], [1, 0, 0], 0.00048, 0.001)
        for y in [-0.054, 0.054]:
            for z in [-0.014, 0.014]:
                cyl([-0.01, y, z], [0, 1, 0], 0.002, 0.001, "satin")
