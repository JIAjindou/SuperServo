"""Free bottle, moving screw axis and independent lid. Truth stays in physics/scoring."""

import metal
import mujoco as mj
import numpy as np
import world
from fine_contact import configure
from world import add, vec

PITCH = 0.004
TURN = 2 * np.pi
SUBSTEPS = 8


def thread(xml, world, parent, local, center):
    # Lightweight screw guide. A weld couples the free lid to the guide only
    # during engagement. Neither the robot nor the guide actuates the lid.
    guide = add(parent, "body", name="Guide", pos=vec(local))
    add(guide, "inertial", pos="0 0 0", mass=".01", diaginertia="2e-6 2e-6 2e-6")
    add(
        guide,
        "joint",
        name="twist",
        type="hinge",
        axis="0 0 1",
        limited="true",
        range="0 7",
        damping=".001",
        frictionloss=".008",
        solreffriction=".001 1",
        solimpfriction=".999 .9999 .0001",
    )
    add(guide, "joint", name="rise", type="slide", axis="0 0 1", limited="false")
    cap = add(world, "body", name="Lid", pos=vec(center))
    add(cap, "freejoint")
    add(
        cap,
        "geom",
        type="cylinder",
        name="cap",
        size=".020 .012",
        mass=".035",
        material="copper",
        condim="4",
        priority="1",
        friction="1.4 .001 .0001",
        solref=".002 1",
        solimp=".95 .99 .0001",
    )
    add(
        cap,
        "geom",
        type="box",
        pos=".009 0 .0121",
        size=".009 .002 .0001",
        material="amber",
        mass="0",
        contype="0",
        conaffinity="0",
    )
    eq = xml.find("equality")
    params = dict(solref=".0015 1", solimp=".99 .999 .0001")
    add(
        eq,
        "joint",
        joint1="rise",
        joint2="twist",
        polycoef=vec([0, PITCH / TURN, 0, 0, 0]),
        **params,
    )
    add(eq, "weld", name="thread", body1="Guide", body2="Lid", torquescale=".05", **params)


def station(xml, w):
    hand = w.find(".//body[@name='Lhand']")
    add(
        hand,
        "camera",
        name="wrist",
        pos="-.105 .035 .054",
        quat="-.36205381 .69622360 .54991828 -.28597136",
        fovy="63",
    )
    center = np.array([0.350, -0.250, 0.18005])
    bottle = add(w, "body", name="Bottle", pos=vec(center))
    add(bottle, "freejoint")
    add(
        bottle,
        "geom",
        type="cylinder",
        name="barrel",
        pos="0 0 -.110",
        size=".029 .070",
        mass=".15",
        material="blue",
        priority="1",
        friction="1.4 .004 .0001",
        condim="4",
        solref=".002 1",
        solimp=".95 .99 .0001",
    )
    # Two flat grip faces on the bottle distribute finger pressure.
    for sign in (-1, 1):
        add(
            bottle,
            "geom",
            type="box",
            pos=vec([sign * 0.029, 0, -0.106]),
            size=".0015 .009 .025",
            mass=".002",
            material="bolt",
            priority="1",
            friction="1.4 .004 .0001",
            condim="4",
            solref=".004 1",
            solimp=".95 .99 .0001",
        )
    for z, r, h, mat in [(-0.040, 0.029, 0.005, "mill"), (-0.0235, 0.014, 0.0115, "blue")]:
        add(
            bottle,
            "geom",
            type="cylinder",
            pos=vec([0, 0, z]),
            size=vec([r, h]),
            mass=".01",
            material=mat,
        )
    add(
        bottle,
        "geom",
        type="cylinder",
        pos="0 0 -.01195",
        size=".010 .00005",
        material="bolt",
        mass="0",
        contype="0",
        conaffinity="0",
    )
    thread(xml, w, bottle, [0, 0, 0], center)
    w.find("camera[@name='front']").attrib.update(
        pos="1.45 -.74 .85", xyaxes=".65 1.23 0 -.48 .25 1.39", fovy="40"
    )
    w.find("camera[@name='side']").attrib.update(
        pos=".95 -.53 .37", xyaxes=".28 .60 0 -.185 .086 .66", fovy="32"
    )
    w.find("camera[@name='top']").attrib.update(pos=".42 -.15 1.22", fovy="32")


class DualPlant:
    def __init__(self):
        self.m = m = configure(
            world.scene(lambda xml, w: metal.scene(xml, w, True, indices=(), custom=station)),
            SUBSTEPS,
        )
        self.d = d = mj.MjData(m)
        # Same downward TCP at (265,-320,360) mm. Bias elbow and wrist
        # for a continuous positive turn starting at relative yaw zero.
        d.qpos[:9] = [
            -0.8369831087129411,
            -1.2185482953753637,
            0.6076090049009323,
            -2.7355894192149433,
            0.5655672200404032,
            1.5834153399559252,
            2.7240437269457836,
            0.04,
            0.04,
        ]
        d.qpos[9:18] = [
            -0.4900263003083367,
            0.6155317869343719,
            -0.0728440464378984,
            -2.3445796462017987,
            -2.107649074292859,
            1.7013147119478864,
            0.6504649416329162,
            0.04,
            0.04,
        ]
        for i in (0, 8):
            m.actuator_gainprm[i : i + 7, 0] = 1
            m.actuator_biasprm[i : i + 7, :3] = 0
            m.actuator_ctrllimited[i : i + 7] = False
        mj.mj_forward(m, d)
        self.thread = m.equality("thread").id
        self.gap = self.angle = self.previous = 0.0
        self.lift_time = self.release = None
        self.drop_time = None
        self.bench = m.geom("bench").id
        self.bottle_id = m.body("Bottle").id
        self.stable = 0
        self.collision = False
        self.ids = [m.body(i).name for i in range(m.nbody)]

    def encoders(self, i):
        sl = slice(i * 9, i * 9 + 9)
        return self.d.qpos[sl].copy(), self.d.qvel[sl].copy()

    def step(self, commands):
        m, d = self.m, self.d
        for i, (tau, grip) in enumerate(commands):
            d.ctrl[8 * i : 8 * i + 7] = tau
            d.ctrl[8 * i + 7] = grip
        mj.mj_step(m, d, nstep=SUBSTEPS)
        mj.mj_forward(m, d)
        bottle, lid = d.body("Bottle"), d.body("Lid")
        R = bottle.xmat.reshape(3, 3).T
        relative = R @ lid.xmat.reshape(3, 3)
        yaw = np.arctan2(relative[1, 0], relative[0, 0])
        self.angle += (yaw - self.previous + np.pi) % TURN - np.pi
        self.previous = yaw
        self.gap = (R @ (lid.xpos - bottle.xpos))[2]
        if (
            self.release is None
            and self.angle >= TURN
            and d.joint("rise").qpos[0] >= PITCH - 0.0002
        ):
            d.eq_active[self.thread] = 0
            self.release = float(d.time)
        # Evaluation only. No contact or task variables feed the controllers.
        pairs = set()
        for a, b in m.geom_bodyid[d.contact.geom]:
            x, y = sorted((self.ids[a], self.ids[b]))
            pairs.add((x, y))
            if x.startswith("L") and x != "Lid" and y.startswith("R"):
                self.collision = True

        def grasp(part, side):
            return all(
                tuple(sorted((part, side + finger + "_finger"))) in pairs
                for finger in ("left", "right")
            )

        self.holding = grasp("Bottle", "R")
        self.gripping = grasp("Lid", "L")
        height = bottle.xpos[2] - 0.180
        if self.lift_time is None and self.holding and height > 0.025:
            self.lift_time = float(d.time)
        # A return to the bench after pickup is irreversible for this trial.
        if self.lift_time is not None and self.drop_time is None:
            on_bench = any(
                c.dist <= 0 and self.bench in c.geom and self.bottle_id in m.geom_bodyid[c.geom]
                for c in d.contact
            )
            if on_bench or bottle.xpos[2] <= 0:
                self.drop_time = float(d.time)
        separated = self.release is not None and self.gap > 0.034 and self.gripping
        self.stable = self.stable + 1 if separated else 0

    def result(self):
        held = self.lift_time is not None and self.drop_time is None
        ok = held and self.release is not None and self.lift_time < self.release
        return dict(
            lift_s=self.lift_time,
            release_s=self.release,
            held=held,
            drop_s=self.drop_time,
            separation_mm=self.gap * 1000,
            stable_ticks=self.stable,
            arm_collision=self.collision,
            success=bool(ok),
        )
