"""Rectify only measured pixels, using fixed wrist pose calibrations."""

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# Top left, top right, bottom right, bottom left in 360x240 calibration images.
CORNERS = {
    "U": [(142, 119), (132, 49), (216, 48), (208, 116)],
    "D": [(157, 110), (151, 45), (208, 35), (203, 93)],
    "R": [(131, 56), (222, 54), (213, 126), (141, 129)],
    "L": [(134, 44), (212, 43), (206, 108), (143, 111)],
    "F": [(143, 47), (228, 50), (217, 121), (150, 116)],
    "B": [(121, 53), (205, 46), (200, 113), (134, 125)],
}


def rectify(im, name, size=80):
    mat, rhs = [], []
    for (u, v), (x, y) in zip(
        [(0, 0), (size, 0), (size, size), (0, size)], CORNERS[name], strict=True
    ):
        x, y = x * im.width / 360, y * im.height / 240
        mat.extend(
            [[u, v, 1, 0, 0, 0, -x * u, -x * v], [0, 0, 0, u, v, 1, -y * u, -y * v]]
        )
        rhs.extend([x, y])
    return im.transform(
        (size, size),
        Image.Transform.PERSPECTIVE,
        np.linalg.solve(mat, rhs),
        Image.Resampling.BICUBIC,
    )


def gallery(photos, bg, mint):
    im = Image.new("RGB", (648, 252), bg)
    d = ImageDraw.Draw(im)
    font = ImageFont.truetype("/System/Library/Fonts/Menlo.ttc", 14)
    for k, (face, col, row) in enumerate(
        [("U", 1, 0), ("L", 0, 1), ("F", 1, 1), ("R", 2, 1), ("B", 3, 1), ("D", 1, 2)]
    ):
        x, y = 18 + col * 99, 2 + row * 84
        d.text((x - 14, y + 32), face, font=font, fill=mint)
        a, b = 423 + 74 * (k % 3), 45 + 98 * (k // 3)
        d.text((a, b - 19), face, font=font, fill=mint)
        if face in photos:
            im.paste(rectify(photos[face], face), (x, y))
            im.paste(photos[face].crop((220, 35, 478, 293)).resize((72, 72)), (a, b))
        else:
            d.rectangle((x, y, x + 79, y + 79), fill="#162c43")
    d.text((423, 2), "WRIST   /   RAW CROPS", fill=mint, font=font)
    return im
