"""Static set dressing for the dual-arm workcell. Dimensions in millimetres."""

from collections import defaultdict

import numpy as np
import trimesh as tm


def install(studio, white):
    groups = defaultdict(list)

    def put(name, obj, at):
        obj.apply_translation(at)
        groups[name].append(obj)

    def box(name, at, dims):
        put(name, tm.creation.box(dims), at)

    def rod(name, a, b, r):
        groups[name].append(tm.creation.cylinder(radius=r, segment=[a, b], sections=16))

    def loop(name, at, r, thickness, vertical=False):
        mesh = tm.creation.torus(
            major_radius=r, minor_radius=thickness, major_sections=44, minor_sections=8
        )
        if vertical:
            mesh.apply_transform(tm.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
        put(name, mesh, at)

    # Back wall, slotted rails and strip lighting
    box("wall", (-552, 0, 650), (20, 3900, 1950))
    box("wall", (50, 1100, 650), (3200, 30, 1950))
    for y in range(-1500, 1501, 500):
        box("alloy", (-537, y, 610), (12, 16, 1480))
        box("dark", (-529, y, 610), (3, 3, 1480))
    for z in (60, 510, 920):
        box("alloy", (-520, 0, z), (48, 3000, 25))
        box("dark", (-495, 0, z), (5, 3000, 6))
    for y in (-740, 0, 740):
        box("dark", (-489, y, 687), (28, 687, 315))
        box("panel", (-472, y, 686), (10, 678, 306))
        for t in range(-310, 311, 31):
            for h in range(552, 831, 30):
                box("dark", (-466, y + t, h), (2, 6, 11))
    box("dark", (-425, 0, 857), (185, 2350, 32))
    box("lamp", (-332, 0, 847), (12, 2340, 14))
    # Hanging leads and spanner rack
    for j, y in enumerate([-590, -395, 365, 565]):
        rod("alloy", (-466, y, 774), (-390, y, 774), 8)
        for k in range(4):
            loop(
                ("black", "teal", "rust", "black")[j],
                (-444 + 10 * k, y, 696 - k * 2),
                77 + k * 2,
                5,
                True,
            )
    for j in range(7):
        y = -160 + j * 47
        z = 753
        box("alloy", (-433, y, z - 65 - j * 5), (8, 13, 130 + j * 10))
        loop("alloy", (-433, y, z), 14, 4, True)
        loop("alloy", (-433, y, z - 130 - j * 10), 12, 4, True)
    # Test equipment with recessed display, scope traces, sockets and knobs
    for y in [-575, 430]:
        for z in [69, 210]:
            box("ivory", (-305, y, z), (247, 348, 132))
            box("dark", (-179, y, z), (9, 330, 110))
            box("glass", (-173, y - 62, z), (7, 177, 88))
            for k in range(8):
                box("grid", (-169, y - 136 + k * 21, z), (1, 1, 82))
            for k in range(5):
                box("grid", (-169, y - 62, z - 36 + k * 18), (1, 170, 1))
            for j in range(39):

                def pt(i):
                    return (-167, y - 140 + 4 * i, z + 17 * np.sin(i * 0.39) + 6 * np.sin(i * 0.71))

                rod("cyan", pt(j), pt(j + 1), 1.25)
            for dy in [58, 95, 132]:
                rod("alloy", (-175, y + dy, z + 23), (-155, y + dy, z + 23), 14)
                rod("black", (-175, y + dy, z - 25), (-157, y + dy, z - 25), 10)
                rod("rust", (-158, y + dy, z - 25), (-153, y + dy, z - 25), 5)
    for j in range(2):
        y = 250 + j * 98
        for i in range(24):
            t = i / 24

            def wire(u):
                return [
                    -158 + 132 * np.sin(u * np.pi),
                    488 - 238 * u + j * 37,
                    44 - 135 * u * (1 - u),
                ]

            rod(("black", "rust")[j], wire(t), wire(t + 1 / 24), 3)
    # Parts drawers and small labeled storage bins
    box("panel", (-325, -25, 146), (248, 414, 292))
    for i in range(4):
        for j in range(5):
            y = -175 + 100 * i
            z = 33 + j * 57
            box("teal" if (i + j) % 4 else "dark", (-194, y, z), (38, 95, 52))
            box("ivory", (-174, y, z + 6), (2, 58, 16))
            box("dark", (-170, y, z - 9), (12, 46, 8))
            for k in range(8):
                box("black", (-172, y - 23 + 3 * k, z + 6), (1, 1 + k % 2, 9))
    for x in [170, 380, 590]:
        y = 630
        box("teal", (x, y, 5), (180, 265, 10))
        for sign in [-1, 1]:
            box("teal", (x + sign * 88, y, 55), (6, 265, 110))
            box("teal", (x, y + sign * 130, 45), (180, 6, 90))
        box("ivory", (x, y - 134, 47), (110, 2, 33))
        for a in range(3):
            for b in range(3):
                u, v = x - 45 + a * 45, y - 75 + b * 75
                rod("alloy", (u, v, 10), (u, v, 60 + 8 * b), 15)
                rod("black", (u, v, 60 + 8 * b), (u, v, 64 + 8 * b), 9)
    # Mat, driver handles, sockets and spare fasteners at the worktop edge
    box("panel", (302, -664, 2), (410, 204, 4))
    for j in range(3):
        x = 154 + 54 * j
        rod("alloy", (x, -745, 16), (x, -620, 16), 4)
        rod("black", (x, -675, 16), (x, -582, 16), 14)
        rod("rust" if j == 0 else "teal", (x, -663, 16), (x, -593, 16), 15)
    for i in range(4):
        for j in range(3):
            x, y = 326 + 45 * i, -722 + 54 * j
            rod("alloy", (x, y, 3), (x, y, 32 + 5 * i), 16)
            rod("black", (x, y, 32 + 5 * i), (x, y, 33 + 5 * i), 9)
    for z in (6, 13, 20, 27):
        loop("black", (754, 284, z), 89, 4)
    palette = dict(
        wall="798895",
        panel="354652",
        dark="242e35",
        alloy="9ba7ad",
        lamp="fff6db",
        ivory="c4c6bf",
        glass="0b202a",
        grid="275465",
        black="171d20",
        teal="187881",
        rust="aa373c",
        cyan="54ecdc",
    )
    for name, parts in groups.items():
        obj = tm.util.concatenate(parts)
        col = np.frombuffer(bytes.fromhex(palette[name]), dtype="uint8") / 255
        v = obj.triangles.reshape(-1, 3) * 0.001
        n = np.repeat(obj.face_normals, 3, axis=0)
        studio.add(
            -1,
            v,
            n,
            np.zeros((len(v), 2)),
            np.arange(len(v)),
            white,
            col,
            0.75 if name == "alloy" else 0.06,
            0.58,
            1.5 if name in ("lamp", "cyan") else 0,
        )
