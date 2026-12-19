import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco as mj
import numpy as np

from kin import TCP, H
from studio import decor, detail, hardware

BASE = Path(__file__).parent
urdf = ET.parse(BASE / "lite.urdf")


def vec(v):
    return " ".join(map(str, v))


def add(w, tag, **kw):
    return ET.SubElement(w, tag, {k: str(v) for k, v in kw.items()})


def box(w, p, s, c, **kw):
    return add(w, "geom", type="box", pos=vec(p), size=vec(s), rgba=c + " 1", **kw)


black = ".095 .11 .13"
silver = ".58 .61 .65"


def cam(w, name, p, t, fov, up=(0, 0, 1)):
    back = np.subtract(p, t)
    right = np.cross(up, back)
    add(
        w,
        "camera",
        name=name,
        pos=vec(p),
        xyaxes=vec(np.r_[right, np.cross(back, right)]),
        fovy=fov,
    )


def arm(xml, w, i, nominal=False):
    pre = ["right", "left"][i] + "_"

    def joint(name):
        return urdf.find(f".//child[@link='{pre + name}']/..")

    def body(parent, name):
        j = joint(name)
        pos = np.fromstring(j.find("origin").get("xyz"), sep=" ")
        if name == "arm_base_link":
            pos[2] = H
        b = add(parent, "body", name=pre + name, pos=vec(pos), gravcomp=0)
        inertia = urdf.find(f"./link[@name='{pre + name}']/inertial")
        I = inertia.find("inertia")
        add(
            b,
            "inertial",
            pos=inertia.find("origin").get("xyz"),
            mass=inertia.find("mass").get("value"),
            fullinertia=vec(
                [I.get("i" + k) for k in ["xx", "yy", "zz", "xy", "xz", "yz"]]
            ),
        )
        if j.get("type") != "fixed":
            l = j.find("limit")
            finger = "finger" in name
            axis = j.find("axis").get("xyz")
            add(
                b,
                "joint",
                name=pre + name,
                type="slide" if finger else "hinge",
                axis=axis,
                range=l.get("lower") + " " + l.get("upper"),
                armature=0.012 if finger else 0.08,
            )
            e = l.get("effort")
            if finger:
                add(
                    xml.find("actuator"),
                    "position",
                    joint=pre + name,
                    kp=3800,
                    kv=18,
                    forcerange="-" + e + " " + e,
                )
            else:
                add(
                    xml.find("actuator"),
                    "motor",
                    joint=pre + name,
                    forcerange="-" + e + " " + e,
                )
        return b

    b = w
    for k, name in enumerate(
        ["arm_base_link"]
        + ["arm_link" + str(j) for j in range(1, 7)]
        + ["gripper_link"]
    ):
        b = body(b, name)
        if not nominal:
            detail(b, k)
            hardware(b, k)
        mesh = "base_link" if k == 0 else name
        if nominal or not i:
            add(
                xml.find("asset"),
                "mesh",
                name=mesh,
                file=str(BASE / "meshes" / (mesh + ".STL")),
            )
        add(
            b,
            "geom",
            type="mesh",
            mesh=mesh,
            **({} if nominal else {"material": "satin" if k in [2, 3] else "graphite"}),
        )
    add(
        b,
        "site",
        name=pre + "tcp",
        pos=vec([TCP - 0.08165, 0, 0]),
        size=".001",
        rgba="0 0 0 0",
    )
    eye = np.fromstring(joint("D405_link").find("origin").get("xyz"), sep=" ")
    box(b, eye + [-0.012, 0, 0], [0.011, 0.021, 0.012], silver)
    box(b, [-0.036, 0, 0.045], [0.006, 0.012, 0.021], black)
    cam(b, pre + "wrist", eye, [0.083, 0, 0], 65)
    for j, sign in enumerate([1, -1]):
        f = body(b, "gripper_finger_link" + str(j + 1))
        if not nominal:
            name = "gripper_finger_link" + str(j + 1)
            if not i:
                add(
                    xml.find("asset"),
                    "mesh",
                    name=name,
                    file=str(BASE / "meshes" / (name + ".STL")),
                )
            add(
                f,
                "geom",
                type="mesh",
                mesh=name,
                material="graphite",
                mass=0,
                contype=0,
                conaffinity=0,
            )
        box(f, [0.004, 0, 0], [0.028, 0.005, 0.007], black).set("rgba", "0 0 0 0")
        box(
            f,
            [0.033, -sign * 0.010, 0],
            [0.007, 0.00345, 0.007],
            ".81 .81 .74",
            friction="1.35 .008 .0001",
            condim=4,
        )
        box(f, [0.032, -sign * 0.003, 0], [0.008, 0.004, 0.007], black).set(
            "rgba", "0 0 0 0"
        )


P = 0.022
A = np.eye(3, dtype=int)
X, Y, Z = A
FACE = {"U": Z, "R": Y, "F": X, "D": -Z, "L": -Y, "B": -X}
RIGHT = {"U": Y, "R": -X, "F": Y, "D": Y, "L": X, "B": -Y}
COLORS = {
    "U": "f6f8ff",
    "R": "ed232e",
    "F": "00b769",
    "D": "ffdc0a",
    "L": "ff7900",
    "B": "1960ff",
}
C = np.array([0.37, -0.19, 0.134])
LOW = np.array([0.32, 0, 0.033])
REST = [np.array([0.245, -0.235, 0.20]), np.array([0.49, 0.10, 0.22])]
MOVES = ("U", "U'", "R", "R'")


def solved():
    return {
        (tuple(n + u * RIGHT[f] + v * np.cross(n, RIGHT[f])), tuple(n)): f
        for f, n in FACE.items()
        for u in (-1, 0, 1)
        for v in (-1, 0, 1)
    }


def permute(state, move):
    if move not in MOVES:
        raise ValueError(move)
    axis = FACE[move[0]]

    def rot(v):
        return tuple(
            axis * np.dot(axis, v) + (1 if len(move) > 1 else -1) * np.cross(axis, v)
        )

    return {
        (rot(p), rot(n)) if np.dot(p, axis) == 1 else (p, n): c
        for (p, n), c in state.items()
    }


def mix(seq):
    state = solved()
    for move in seq:
        state = permute(state, move)
    return state


def build(face):
    axis = FACE[face]

    def setup(xml, w):
        core = add(w, "body", name="core", pos=vec(LOW))
        add(core, "freejoint")
        layer = add(core, "body", name="layer")
        add(
            layer,
            "joint",
            name="turn",
            type="hinge",
            axis=vec(axis),
            damping=".002",
            frictionloss=".001",
        )
        for active, body in enumerate((core, layer)):
            add(
                body,
                "geom",
                name="shell" + str(active),
                type="box",
                size=vec((1.5 - (0.5 + 0.5 * active) * axis) * P - 0.00025),
                pos=vec((1 if active else -0.5) * axis * P),
                mass=".025" if active else ".05",
                condim="4",
                rgba="0 0 0 0",
                friction="1.5 .012 .0001",
                priority="1",
                solref=".002 1",
            )

        def tile(p):
            return layer if np.dot(axis, p) == 1 else core

        for ix in np.ndindex(3, 3, 3):
            p = np.array(ix) - 1
            add(
                tile(p),
                "geom",
                type="box",
                size=vec([P * 0.485] * 3),
                pos=vec(p * P),
                rgba=".035 .05 .08 1",
                contype="0",
                conaffinity="0",
                mass="0",
            )
        for k, (p, n) in enumerate(solved()):
            add(
                tile(p),
                "geom",
                name=f"s{k}",
                type="box",
                size=vec(0.0096 - 0.0092 * np.abs(n)),
                pos=vec(P * np.array(p) + 0.01086 * np.array(n)),
                contype="0",
                conaffinity="0",
                mass="0",
            )

    xml = ET.Element("mujoco")
    add(xml, "compiler", angle="radian", inertiafromgeom="auto", balanceinertia="true")
    add(xml, "option", timestep=1 / 3000, cone="elliptic", impratio=10, iterations=40)
    vis = add(xml, "visual")
    add(vis, "global", offwidth=1280, offheight=800)
    add(vis, "map", znear=0.002)
    add(vis, "headlight", ambient=".57 .57 .57", diffuse=".18 .18 .18")
    asset = add(xml, "asset")
    add(vis, "quality", shadowsize=4096, offsamples=4)
    for name, color, spec, shine in [
        ("satin", ".62 .635 .65 1", 0.57, 0.25),
        ("graphite", ".115 .127 .142 1", 0.4, 0.34),
        ("glass", ".04 .10 .165 1", 0.9, 0.8),
    ]:
        add(asset, "material", name=name, rgba=color, specular=spec, shininess=shine)
    add(xml, "actuator")
    w = add(xml, "worldbody")
    add(
        w,
        "light",
        pos=".5 -.5 1.4",
        dir="-.1 .1 -1",
        diffuse=".38 .37 .35",
        type="directional",
    )
    decor(xml, w)
    box(
        w,
        [0.39, 0, -0.024],
        [0.30, 0.68, 0.024],
        "1 1 1",
        name="table",
        material="linen",
    )
    for x in [0.22, 0.46]:
        for y in [-0.25, 0.25]:
            box(
                w,
                [x, y, 0.0001],
                [0.012, 0.008, 0.0001],
                ".98 .96 .87",
                contype=0,
                conaffinity=0,
            )
    box(w, [1.13, 0, 0.4], [0.005, 1, 1], "1 1 1", material="curtain")

    box(w, [0, 0, H - 0.032], [0.061, 0.399, 0.032], black)
    box(w, [-0.05, 0, H + 0.21], [0.032, 0.043, 0.23], black)
    box(w, [-0.05, 0, H + 0.46], [0.031, 0.043, 0.055], black)
    box(w, [0, 0, H + 0.50], [0.048, 0.076, 0.032], black)
    add(
        w,
        "light",
        pos=".12 .52 .83",
        dir=".3 -.4 -1",
        diffuse=".21 .21 .23",
        castshadow="false",
    )
    cam(w, "head", [0.055, 0.0315, H + 0.50908], [0.4, 0, 0.06], 63)
    cam(w, "side", [1.06, 0.165, 0.61], [0.225, 0, 0.255], 52)
    cam(w, "bench", [0.56, 1.09, 0.52], [0.225, 0, 0.185], 44)
    for i in range(2):
        arm(xml, w, i)
    setup(xml, w)
    return mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
