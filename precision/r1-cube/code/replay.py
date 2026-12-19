"""Render external cameras from logged actions. Keep original window, clock and waits."""

import json
import sys
from itertools import pairwise
from pathlib import Path

import imageio_ffmpeg as ff
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from inspection import scan
from run import Trial, solved
from waypoints import compile_text

p = Path(sys.argv[1])
score = json.loads((p / "score.json").read_text())
events = list(map(json.loads, (p / "events.jsonl").read_text().splitlines()))
start = json.loads((p / "sky.json").read_text())["wall"]
samples = np.loadtxt(p / "frames.txt")
s = Trial(
    score["scramble"],
    rate=score.get("rate", 1),
    seed=score.get("seed"),
    limit_roll=score.get("roll_cap"),
)
video = ff.read_frames(str(p / "skydive.mp4"))
meta = next(video)
w, h = meta["size"]
outw = 1392
outh = round(h / w * outw / 2) * 2
rw = 2 * int((outh - 70) * 0.375)
rh = 2 * int(rw / 3)
writer = ff.write_frames(
    str(p / "paired.mp4"),
    (outw + rw, outh),
    fps=meta["fps"],
    codec="libx264",
    macro_block_size=2,
    output_params=["-crf", "17", "-preset", "veryfast", "-movflags", "+faststart"],
)
writer.send(None)
font = ImageFont.truetype("/System/Library/Fonts/Menlo.ttc", 18)
k = 0


def views():
    return [Image.fromarray(s.view(name)) for name in ("side", "bench")]


snap = views()
snap[0].save(p / "start.png")


def until(t, tag):
    global k
    while k / meta["fps"] < t - start:
        raw = next(video, None)
        if raw is None:
            return
        frame = Image.new("RGB", (outw + rw, outh), "#0e1926")
        frame.paste(Image.frombytes("RGB", (w, h), raw).resize((outw, outh)), (0, 0))
        dr = ImageDraw.Draw(frame)
        for j, im in enumerate(snap):
            y = j * (outh // 2)
            frame.paste(im.resize((rw, rh)), (outw, y + 34))
            dr.text(
                (outw + 14, y + 5),
                [
                    "R1 LITE    /    SIM REPLAY     " + tag,
                    "BENCH CAMERA    /    REPLAY ONLY",
                ][j],
                font=font,
                fill="#68e4ca",
            )
        writer.send(frame.tobytes())
        k += 1


try:
    groups = []
    for e, r in pairwise(events):
        if e["event"] == "plan" and "route" in e:
            until(e["wall"], "PLANNING")
            _, groups = compile_text(s, e["route"])
        if e["event"] != "action":
            continue
        until(e["wall"], "WAITING")
        m = e["move"]

        def update(m=m):
            global snap
            t = np.interp(s.d.time, samples[:, 0], samples[:, 1])
            until(t, m)
            snap = views()
            if abs(s.d.time - 4.3) < 0.001:
                snap[0].save(p / "lift.png")
            if 0.67 < abs(s.d.qpos[-1]) < 0.92 and not (p / "turn.png").exists():
                snap[0].save(p / "turn.png")

        s.callback = update
        if m == "Inspect":
            scan(s)
        elif m == "Reposition":
            s.execute(groups.pop(0))
        elif m in ("Approach", "Lift"):
            s.lift(groups.pop(0) if groups else None)
        elif m == "Place":
            s.place(groups.pop(0))
        else:
            s.turn(m, groups.pop(0) if groups else None)
        assert abs(s.d.time - r["sim"]) < 1e-6
        snap = views()
        until(r["wall"], m)
    until(events[-1]["wall"], "WAITING")
    if "placed" in score:
        assert s.table_ok() == score["placed"]
        snap[0].save(p / "table.png")
    assert (not score["success"] or s.state == solved()) and abs(
        s.zmin - score["min_height_m"]
    ) < 1e-7
    assert abs(k / meta["fps"] - (events[-1]["wall"] - start)) < 0.041
    print("verified frames", k)
finally:
    s.close()
    writer.close()
    video.close()
