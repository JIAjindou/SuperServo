import numpy as np
from PIL import ImageDraw, ImageFont


def overlay(h, s):
    k = s.m.camera("head").id
    f = 160 / np.tan(np.deg2rad(s.m.cam_fovy[k] / 2))
    dr = ImageDraw.Draw(h)
    ink = "#092039"
    font = ImageFont.truetype("/System/Library/Fonts/Menlo.ttc", 13)

    def project(points):
        cloud = (points - s.d.cam_xpos[k]) @ s.d.cam_xmat[k].reshape(3, 3)
        return [(240 - f * x / z, 160 + f * y / z) for x, y, z in cloud if z < -0.02]

    def stroke(uv, c, width):
        if len(uv) > 1:
            dr.line(uv, ink, width + 3, joint="curve")
            dr.line(uv, c, width, joint="curve")

    colors = ["#25f5fa", "#ffb42c"]
    arcs = []
    for idx, (i, path, g, plan) in enumerate(s.route):
        if g is not None:
            continue
        if abs(path[-1, 3] - path[0, 3]) > 0.01:
            if path[0, 3] == 0 or idx == s.current:
                arcs.append((idx, i, path))
            continue
        uv = project(path[:: max(1, len(path) // 60), :3])
        c = colors[i]
        stroke(uv, c, 4 if idx == s.current else 2)
        if uv:
            x, y = uv[-1]
            dr.ellipse((x - 4, y - 4, x + 4, y + 4), fill=c, outline=ink, width=2)
    for idx, i, path in arcs:
        a = path[:, 3]
        direction = np.zeros((len(a), 3))
        direction[:, 0] = np.cos(a)
        direction[:, 1 + i] = (1 if i else -1) * np.sin(a)
        uv = project(path[:, :3] + 0.068 * direction)
        if len(uv) < 8:
            continue
        stroke(uv, colors[i], 4 if idx == s.current else 2)
        tip = np.array(uv[-1])
        v = tip - uv[int(0.7 * len(uv))]
        v = v / max(np.linalg.norm(v), 0.001)
        n = np.array([-v[1], v[0]])
        dr.polygon(
            [
                tuple(tip + 4 * v),
                tuple(tip - 8 * v + 5 * n),
                tuple(tip - 8 * v - 5 * n),
            ],
            fill=colors[i],
            outline=ink,
        )
        if idx == s.current:
            x, y = uv[min(s.progress, len(uv) - 1)]
            dr.ellipse((x - 4, y - 4, x + 4, y + 4), "white", ink)
    if s.route:
        for i, arm in enumerate(s.arms):
            # Forward kinematics using the independent controller model and encoders.
            x, y = (
                project(arm.h.site_xpos[:1])[0]
                if s.current >= 0
                else project(s.ps[i : i + 1])[0]
            )
            dr.ellipse((x - 6, y - 6, x + 6, y + 6), fill="white", outline=ink, width=2)
            dr.ellipse((x - 3, y - 3, x + 3, y + 3), fill=colors[i])
    dr.rounded_rectangle((8, 8, 287, 34), 6, fill=ink)
    dr.text((16, 13), "ROUTE", fill="white", font=font)
    dr.text((73, 13), "R ARM", fill=colors[0], font=font)
    dr.text((132, 13), "L ARM", fill=colors[1], font=font)
    dr.text((190, 13), "○ TCP", fill="white", font=font)
