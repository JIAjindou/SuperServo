import json
import secrets
import sys
import time
import tkinter as tk
from pathlib import Path

import numpy as np
from PIL import Image, ImageTk

from inspection import scan
from overlay import overlay
from run import Trial
from scene import BASE, REST, solved
from waypoints import compile_text, expand, is_shortcut, pickup_rows

sys.path.insert(0, str(BASE.parents[1] / "bottle-cap/code"))
from cap_window import Capture

bg = "#0d1826"
mint = "#68e4ca"
root = tk.Tk()
root.title("R1 Lite Cube Lab")
root.resizable(False, False)
root.configure(bg=bg, padx=12, pady=10)
folder = BASE / "results" / str(time.time_ns())
folder.mkdir(parents=True)
pairs = 3 if "--six" in sys.argv else 2 if "--four" in sys.argv else 1
order = secrets.choice(["UR", "RU"]) * pairs
seq = [f + secrets.choice(["", chr(39)]) for f in order]
if "--repeat-scene" in sys.argv:
    previous = Path(sys.argv[sys.argv.index("--repeat-scene") + 1]) / "score.json"
    seq = json.loads(previous.read_text())["scramble"]
fast = "--fast" in sys.argv
roll_limit = 4.55 if fast else None
s = Trial(
    seq,
    limit_roll=roll_limit,
    rate=7.05 if fast else 1 if "--normal" in sys.argv else 2,
    seed=2239059175
    if fast
    else None
    if "--ideal" in sys.argv
    else secrets.randbits(32),
)


def label(row, col, txt="", span=1, color="#e8effa", size=13):
    w = tk.Label(
        root, text=txt, bg=bg, fg=color, font=("Menlo", size, "bold"), anchor="w", bd=0
    )
    w.grid(row=row, column=col, columnspan=span, padx=6, pady=4, sticky="ew")
    return w


label(0, 0, f"R1 LITE   /   ROUTE + NDO    •    SIM  {s.rate}×", color=mint, size=16)
status = label(0, 1, "READY   /   Click cube for RGB-D", 2, mint, 16)
label(1, 0, "01    HEAD RGB-D    /    click for XYZ")
label(1, 1, "02   U   TOP   /   R on right")
label(1, 2, "03   R   RIGHT   /   U above")
main, rw, lw = [label(2, i) for i in range(3)]
measure = label(3, 0, "RGB-D   /   click cube top for XYZ mm", color=mint)
gallery_title = label(3, 1, "WRIST PHOTOS    /    Flip & inspect", color=mint)
hist = label(3, 2, "TURNS    /    none", color=mint)
editor = tk.Text(
    root,
    width=46,
    height=13,
    font=("Menlo", 14),
    bg="#162c43",
    fg="white",
    insertbackground=mint,
    undo=True,
    wrap="none",
)
editor.grid(row=4, column=0, sticky="ew", padx=6)
before = label(4, 1, span=2)
photos = {}


def draw_gallery():
    from wrist_net import gallery

    show(before, gallery(photos, bg, mint))


def save_view(name, cam):
    im = Image.fromarray(s.view(cam))
    out = folder / ("scan-" + str(s.steps) + "-" + name + ".png")
    im.save(out)
    photos[name] = im
    draw_gallery()
    root.update()


enc = label(5, 0, "", 3)
bar = tk.Frame(root, bg=bg)
bar.grid(row=7, column=0, columnspan=3, sticky="ew")
moves = []
audit = []
buttons = []
busy = False


def log(event, **kw):
    with (folder / "events.jsonl").open("a") as fp:
        print(
            json.dumps(
                dict(event=event, wall=time.monotonic() - start, sim=s.d.time, **kw)
            ),
            file=fp,
        )


def show(w, im):
    w.im = ImageTk.PhotoImage(im)
    w.configure(image=w.im)


def render():
    global pair
    h = Image.fromarray(s.view("head")).resize((480, 320))
    overlay(h, s)
    show(main, h)
    pair = Image.new("RGB", (320, 106))
    for j, (name, w) in enumerate([("right_wrist", rw), ("left_wrist", lw)]):
        im = Image.fromarray(s.view(name))
        if j == 0:
            im = im.transpose(Image.Transpose.ROTATE_270)
        im = im.crop(
            (
                (im.width - 480) // 2,
                (im.height - 480) // 2,
                (im.width + 480) // 2,
                (im.height + 480) // 2,
            )
        )
        if j == 1 and s.holder == 0 and np.linalg.norm(s.ps[1] - REST[1]) < 0.002:
            im = im.crop((205, 8, 433, 236))
        show(w, im.resize((320, 320)))
        pair.paste(im.resize((106, 106)), (j * 116, 0))
    q = np.concatenate([a.h.qpos for a in s.arms])
    enc.configure(
        text="   |   ".join(
            [
                f"{n}  "
                + " ".join(f"{round(x):4d}" for x in np.degrees(q[i : i + 6]))
                + f" deg    gap {round((q[i + 6] - q[i + 7]) * 1000):2d} mm"
                for n, i in [("RIGHT", 0), ("LEFT", 8)]
            ]
        )
    )
    root.update()


def click(e):
    global measured
    measured = None
    u, v = int(e.x * 1.5), int(e.y * 1.5)
    if u >= 720 or v >= 480:
        return
    if busy:
        return
    d = s.view("head", True)[v, u]
    if not np.isfinite(d):
        measure.configure(text="No depth here. Click a nearby pixel.")
        return
    k = s.m.camera("head").id
    f = 240 / np.tan(np.deg2rad(s.m.cam_fovy[k] / 2))
    p = (
        s.d.cam_xpos[k]
        + s.d.cam_xmat[k].reshape(3, 3) @ np.array([u - 359.5, 239.5 - v, -f]) * d / f
    )
    global pixel
    pixel = p * 1000
    msg = "XYZ " + " ".join(f"{x:.1f}" for x in pixel)
    if s.holder is None and abs(p[2] - 0.066) < 0.005:
        try:
            center = s.locate(p[:2]) * 1000
            measured = center / 1000
            msg += "   |   Center " + " ".join(f"{x:.1f}" for x in center)
        except ValueError:
            pass
    measure.configure(text=msg)
    log("pixel", xyz=pixel.tolist())
    editor.focus_set()


main.bind("<Button-1>", click)


def finish():
    if busy:
        return
    log("finish")
    if capture:
        capture.close()
    score = {
        "scramble": seq,
        "rate": s.rate,
        "roll_cap": roll_limit,
        "peak_speed_fraction": s.peak_speed,
        "seed": s.seed,
        "moves": moves,
        "angles": audit,
        "sim": s.d.time,
        "actual_margin_rad": s.actual_margin,
        "min_height_m": s.zmin,
        "min_command_margin_rad": s.margin,
        "collisions": list(s.hits),
        "placed": s.table_ok(),
        "release_height_m": s.release_height,
        "final_xyz_mm": (s.d.qpos[16:19] * 1000).tolist(),
        "success": bool(
            s.table_ok()
            and s.peak_speed <= 1
            and not s.hits
            and s.actual_margin > 0
            and s.zmin > 0.10
            and s.state == solved()
            and len(moves) == len(audit)
        ),
    }
    (folder / "score.json").write_text(json.dumps(score, indent=2))
    s.close()
    root.destroy()


pixel = None
measured = None
cache = None


def insert():
    if pixel is not None:
        editor.insert("insert", " ".join(f"{a:.2f}" for a in pixel) + " ")
        editor.focus_set()


def pick():
    if s.holder is not None or measured is None:
        status.configure(text="Click cube top for RGB-D before Pick")
        return
    if editor.get("1.0", "end").strip() not in ("", "Pick"):
        status.configure(text="Clear editor to draft a new Pick route")
        return
    editor.delete("1.0", "end")
    editor.insert("1.0", "Pick")
    inspect_route()
    editor.focus_set()


def preview():
    global cache
    raw = editor.get("1.0", "end").strip()
    if not raw:
        return
    if cache and cache[0] == raw:
        return cache
    cache = None
    if raw == "Pick":
        if s.holder is not None or measured is None:
            raise ValueError("Click cube top for RGB-D before Pick")
        raw = pickup_rows(measured)
        log("pick_preview", measured=measured.tolist())
        editor.delete("1.0", "end")
        editor.insert("1.0", raw)
    if s.holder is not None and is_shortcut(raw):
        raw = expand(s, raw.split())
        editor.delete("1.0", "end")
        editor.insert("1.0", raw)
        editor.see("1.0")
    actions, groups = compile_text(s, raw)
    log("preview", actions=actions)
    cache = (raw, actions, groups)
    status.configure(text="PREVIEW   /   " + "  ".join(actions))
    render()
    return cache


def inspect_route():
    try:
        preview()
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as e:
        status.configure(text="EDIT   /   " + str(e)[:48])


def act(event=None, observe=False):
    global busy, cache, measured
    if busy:
        return "break"
    observe = observe or editor.get("1.0", "end").strip() in ("Flip", "Inspect")
    busy = True
    for b in buttons:
        b.configure(state="disabled")
    launched = False
    try:
        if observe:
            if s.holder is None:
                raise ValueError("Pick up before inspecting")
            if editor.get("1.0", "end").strip() not in ("", "Flip", "Inspect"):
                raise ValueError("Clear the editor before inspecting")
            result = ("", ["Inspect"], [None])
        else:
            result = preview()
        if result is None:
            return "break"
        raw, actions, groups = result
        cache = None
        measured = None
        if observe:
            log("plan", actions=actions)
        else:
            log("plan", actions=actions, route=raw)
        launched = True
        editor.configure(state="disabled")
        anchor = time.monotonic() - s.d.time

        def frame():
            with (folder / "frames.txt").open("a") as fp:
                print(s.d.time, time.monotonic() - start, file=fp)
            render()
            time.sleep(max(0, anchor + s.d.time - time.monotonic()))

        s.callback = frame
        for n, (m, group) in enumerate(zip(actions, groups, strict=True)):
            log("action", move=m)
            status.configure(text=f"EXECUTING   {n + 1}/{len(actions)}    /    {m}")
            if m == "Inspect":
                photos.clear()
                gallery_title.configure(text="WRIST PHOTOS    /    acquiring")
                scan(s, save_view)
                gallery_title.configure(text=f"NET   /   after {len(moves)} turns")
            elif m == "Reposition":
                s.execute(group)
            elif m in ("Approach", "Lift"):
                s.lift(group)
            elif m == "Place":
                s.place(group)
            else:
                moves.append(m)
                audit.append(float(s.turn(m, group)))
            hist.configure(text="TURNS   /   " + (" ".join(moves[-8:]) or "none"))
            if s.seed is not None:
                time.sleep(0.05)
                s.history.clear()
            log("ready", move=m)
            render()
        if s.placed:
            status.configure(text="PLACEMENT COMPLETE    /    Finish trial")
            buttons[-1].configure(state="normal")
            return "break"
        status.configure(
            text="READY    /    Flip & inspect or plan turns"
            if s.holder is not None
            else "READY    /    Inspect grip and continue ROUTE"
        )
        editor.configure(state="normal")
        editor.delete("1.0", "end")
        editor.focus_set()
    except (RuntimeError, ValueError, np.linalg.LinAlgError) as e:
        cache = None
        if launched:
            status.configure(text="STOPPED    /    Finish trial")
            log("fault", error=str(e))
            buttons[-1].configure(state="normal")
            return "break"
        status.configure(text="EDIT   /   " + str(e)[:48])
        log("invalid", error=str(e))
    finally:
        if str(editor.cget("state")) == "normal":
            for b in buttons:
                b.configure(state="normal")
        busy = False
        render()
    return "break"


label(
    6,
    0,
    "L/R X Y Z mm roll° sec pass/stop/open/close   |   Or enter turns separated by spaces   |   Place after solving",
    3,
    mint,
)


def draft_place():
    if s.holder is None or editor.get("1.0", "end").strip():
        status.configure(text="Hold cube and clear editor before Place")
        return
    editor.insert("1.0", "Place")
    inspect_route()


def add_move(token):
    if s.holder is None:
        status.configure(text="Pick up before turning")
        return
    txt = editor.get("1.0", "end").strip()
    if not txt or all(t in ("U", "U'", "R", "R'") for t in txt.split()):
        editor.insert("end", (" " if txt else "") + token)
        editor.focus_set()
    else:
        status.configure(text="Finish editing the current ROUTE")


label(
    7,
    0,
    "CW facing the layer   •   ' = CCW   •   U image bottom = front   •   R image left = front   •   Preview expands turns",
    3,
)
bar.grid(row=8)
for txt, command in [
    ("Insert XYZ", insert),
    ("Pick from RGB-D", pick),
    ("Flip & inspect", lambda: act(observe=True)),
    ("U CW", lambda: add_move("U")),
    ("U' CCW", lambda: add_move("U'")),
    ("R CW", lambda: add_move("R")),
    ("R' CCW", lambda: add_move("R'")),
    ("Preview ROUTE", inspect_route),
    ("Run ROUTE   ⌘↵", act),
    ("Place", draft_place),
    ("Finish trial", finish),
]:
    b = tk.Button(bar, text=txt, font=("Menlo", 13, "bold"), command=command)
    b.pack(side="left", expand=True, fill="x", padx=3)
    buttons.append(b)
editor.bind("<Command-Return>", act)
editor.bind("<Control-Return>", act)
editor.focus_set()
root.protocol("WM_DELETE_WINDOW", finish)
draw_gallery()
render()
root.lift()
start = time.monotonic()
(folder / "clock.txt").write_text(str(start))
capture = Capture(folder, start) if "--sky" in sys.argv else None
print(folder, flush=True)
root.mainloop()
