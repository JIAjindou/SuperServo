"""Camera projections of commanded TCP paths only. Never query scene objects."""

from functools import lru_cache

import numpy as np
from PIL import ImageDraw, ImageFont

COLORS = ("#53f5da", "#ffbf58")
INK = "#0b1a27"
font = lru_cache(None)(ImageFont.load_default)


def planned(plan):
    tracks = []
    for i in range(2):
        points = []
        for k in [0] + list(range(19, len(plan) - 1, 20)) + [len(plan) - 1]:
            ref = plan[k][i][0]
            points.append([*ref[1], ref[4], ref[0]])
        tracks.append(np.asarray(points))
    return tracks


def paint(im, m, d, camera, tracks, step=0):
    if not tracks:
        return
    w, h = im.size
    scale = w / 460
    f = h / (2 * np.tan(np.deg2rad(m.cam_fovy[camera]) / 2))
    pen = ImageDraw.Draw(im)

    def project(xyz):
        local = (xyz - d.cam_xpos[camera]) @ d.cam_xmat[camera].reshape(3, 3)
        return local[:, :2] * [f, -f] / np.maximum(0.01, -local[:, 2:3]) + [w / 2, h / 2]

    def stroke(pts, color, width=2):
        pts = list(map(tuple, pts))
        if len(pts) < 2:
            return
        for c, t in [(INK, width + 2), (color, width)]:
            pen.line(pts, fill=c, width=max(1, round(t * scale)), joint="curve")

    for arm, (track, color) in enumerate(zip(tracks, COLORS)):
        if not len(track) or not track[-1, 4]:
            continue
        xy = project(track[:, :3])
        j = min(step, len(track) - 1)
        stroke(xy, color)
        stroke(xy[: j + 1], "#e4f5ff", 1)
        last = None
        for n in [*np.flatnonzero(np.diff(track[:, 4])), len(track) - 1]:
            x, y = xy[n]
            if last is not None and np.linalg.norm(xy[n] - last) < 16 * scale:
                continue
            last = xy[n]
            r = 7 * scale
            pen.ellipse((x - r, y - r, x + r, y + r), fill=INK, outline=color, width=round(scale))
            pen.text(
                (x, y), str(int(track[n, 4])), font=font(round(10 * scale)), anchor="mm", fill=color
            )
        x, y = xy[j]
        r = 4 * scale
        pen.ellipse((x - r, y - r, x + r, y + r), fill=color, outline=INK, width=round(scale))
        if np.ptp(track[:, 3]) > 0.02:
            a = np.linspace(track[0, 3], track[j, 3], max(2, 2 * j + 1))
            arc = track[j, :3] + 0.043 * np.column_stack((np.cos(a), np.sin(a), np.zeros_like(a)))
            stroke(project(arc), color)
            stroke(project(np.array([track[j, :3], arc[-1]])), color, 1)
        label = f"{'LR'[arm]}  {np.rad2deg(track[j, 3]):.0f} / {np.rad2deg(track[-1, 3]):.0f}°"
        pen.text(
            ((10 + arm * 135) * scale, h - 18 * scale),
            label,
            font=font(round(12 * scale)),
            fill=color,
            stroke_width=round(2 * scale),
            stroke_fill=INK,
        )
