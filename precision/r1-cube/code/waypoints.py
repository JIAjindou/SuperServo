"""Editable table-frame waypoints. A blank line separates physical turns."""

import numpy as np

from scene import MOVES
from servo import parse_rows


def expand(s, actions):
    if actions != ["Place"] and (
        not actions or len(actions) > 8 or any(m not in MOVES for m in actions)
    ):
        raise ValueError("Use 1-8 turns, e.g. U or R'")
    groups = s.prepare(actions)
    blocks = []
    for group in groups:
        rows = []
        for idx in group:
            i, path, g, _ = s.route[idx]
            if g is None:
                pose = path[-1]
                xyz = " ".join(f"{x * 1000:.2f}" for x in pose[:3])
                rows.append(
                    f"{'RL'[i]} {xyz} {np.degrees(pose[3]):.1f} {s.durations[idx]:.3f} stop"
                )
            elif rows and rows[-1].startswith("RL"[i]) and rows[-1].endswith("stop"):
                rows[-1] = rows[-1][:-4] + ("open" if g > 0.04 else "close")
            else:
                xyz = " ".join(f"{x * 1000:.2f}" for x in path[-1, :3])
                rows.append(
                    f"{chr(82 if i == 0 else 76)} {xyz} {np.degrees(path[-1, 3]):.1f} .2 "
                    + ("open" if g > 0.04 else "close")
                )
        blocks.append("\n".join(rows))
    return "\n\n".join(blocks)


def compile_text(s, text):
    blocks = []
    lines = []
    for line in text.strip().splitlines() + [""]:
        if not line.strip():
            if lines:
                blocks.append(lines)
            lines = []
            continue
        fields = line.split()
        if fields[0] not in ("L", "R"):
            raise ValueError("Start each row with L or R")
        lines.append(("RL".index(fields[0]), parse_rows(" ".join(fields[1:]))[0]))
    if not 1 <= len(blocks) <= 8 or sum(map(len, blocks)) > 128:
        raise ValueError("Use 1-8 blocks, up to 128 rows")
    if s.holder is None and len(blocks) != 1:
        raise ValueError("Submit pickup first")
    poses = np.column_stack((s.ps, s.roll))
    routes = []
    groups = []
    actions = []
    for block in blocks:
        group = []
        chain = []
        for j, (i, row) in enumerate(block):
            chain.append(row)
            if row.action == "pass":
                if j + 1 >= len(block) or block[j + 1][0] != i:
                    raise ValueError("pass needs another point for same arm")
                continue
            end = np.r_[np.asarray(row.xyz) / 1000, row.yaw]
            arm = s.arms[i]
            plan = list(arm.compile(poses[i], end, row.seconds, rows=chain))
            bounds = arm.m.jnt_range[:6]
            q = np.array([sample[0] for sample in plan])
            if np.any(q <= bounds[:, 0]) or np.any(q >= bounds[:, 1]):
                raise ValueError("Route reaches a joint limit")
            path = np.array([*arm.path, end])
            poses[i] = end
            chain = []
            group.append(len(routes))
            routes.append((i, path, None, plan))
            if row.action in ("open", "close"):
                group.append(len(routes))
                routes.append(
                    (
                        i,
                        np.array([end, end]),
                        0.045 if row.action == "open" else 0.031,
                        [],
                    )
                )
        if s.holder is None:
            actions.append(
                "Approach"
                if s.pick is None
                and not any(i == 0 and r.action == "close" for i, r in block)
                else "Lift"
            )
        else:
            turns = [(i, row.yaw) for i, row in block if abs(row.yaw) > 1.4]
            if (
                not turns
                and len(blocks) == 1
                and any(i == 0 and r.action == "open" for i, r in block)
            ):
                actions.append("Place")
                groups.append(group)
                continue
            if not turns and len(blocks) == 1:
                actions.append("Reposition")
                groups.append(group)
                continue
            if not turns or len({i for i, _ in turns}) != 1:
                raise ValueError("One turning wrist per block")
            i, a = turns[0]
            actions.append("UR"[i] + ("'" if a < 0 else ""))
        groups.append(group)
    s.current = -1
    s.route = routes
    return actions, groups


def pickup_rows(center):
    """The input is an RGB-D estimate in metres, never an object state."""
    from scene import C, Y, Z

    offset = 0.012 * Z - 0.014 * Y
    grip = center + offset
    targets = [
        (grip + 0.067 * Z, 1.70, "stop"),
        (grip, 0.55, "close"),
        (C + offset, 1.45, "stop"),
    ]
    return "\n".join(
        "R " + " ".join(f"{x * 1000:.2f}" for x in pt) + f" 0 {t} {action}"
        for pt, t, action in targets
    )


def is_shortcut(raw):
    fields = raw.split()
    return fields == ["Place"] or bool(fields) and all(item in MOVES for item in fields)
