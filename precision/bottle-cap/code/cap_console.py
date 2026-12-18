"""Camera-only task UI. No example plan, contact flags or scoring channels."""

import json
import time
import tkinter as tk

import mujoco as mj
import numpy as np
from PIL import ImageDraw, ImageTk
from studio_live import Studio

from cap_paths import paint, planned
from cap_route import DT, parse
from dual_run import Dual
from lab_background import install

BG = "#101923"
FG = "#e1edf3"
ACCENT = "#61e3c7"


class Console:
    def __init__(self, root, folder, record=False):
        self.root = root
        root.title("PANDA   /   DUAL CAP ROUTE")
        root.configure(bg=BG)
        self.folder = folder
        self.folder.mkdir(parents=True)
        self.dual = Dual()
        self.plant = self.dual.plant
        self.robots = self.dual.arms
        self.studio = Studio(self.plant.m, preview=True, hd=True, background=install)
        self.studio.payload = True
        self.size = min(
            460, (root.winfo_screenwidth() - 420) // 2, (root.winfo_screenheight() - 175) * 2 // 3
        )
        self.height = self.size * 3 // 4
        self.frames = [self.plant.d.qpos.copy()]
        self.frame_times = [0.0]
        self.yaw = [0.0, 0.0]
        self.tracks = []
        self.preview_job = None
        self.pending = None
        self.editing = False
        self.plan = []
        self.index = 0
        self.events = (self.folder / "events.jsonl").open("w", buffering=1)
        self.views = []
        self.started = time.monotonic()
        (self.folder / "clock.txt").write_text(repr(self.started))
        if record:
            (self.folder / "sky-required").touch()
        print(self.folder, flush=True)
        for i, name in enumerate(("FRONT", "TOP   /   click for RGB-D", "SIDE", "WRIST")):
            widget = tk.Label(root, bg=BG, bd=0)
            widget.grid(row=i // 2, column=i % 2, padx=2, pady=2)
            self.views.append((widget, name))
        self.views[1][0].bind("<Button-1>", self.pick)
        pane = tk.Frame(root, bg=BG)
        pane.grid(row=0, column=2, rowspan=2, sticky="n", padx=12)

        def label(parent, text, **kw):
            w = tk.Label(parent, text=text, bg=BG, fg=ACCENT, font=("Menlo", 13), **kw)
            w.pack(anchor="w", pady=5)
            return w

        label(pane, "L  Mint   /   R  Gold   ·   Plan")
        label(pane, "Arm  " + "X  Y  Z  yaw°  seconds  action")
        label(pane, "mm   ·   absolute yaw   ·   CCW +")
        label(pane, "pass  /  stop  /  close  /  open")
        self.editor = tk.Text(
            pane,
            width=38,
            height=16,
            font=("Menlo", 14),
            bg="#203044",
            fg=FG,
            insertbackground=FG,
            wrap="none",
            undo=True,
        )
        self.editor.pack()
        self.editor.bind("<<Modified>>", self.changed)
        self.editor.bind("<Command-Return>", self.submit)
        self.editor.bind("<Control-Return>", self.submit)
        self.run = tk.Button(pane, text="Run ROUTE    ⌘ ↵", command=self.submit)
        self.run.pack(fill="x", pady=6)
        self.status = label(pane, "READY", wraplength=345, justify="left")
        self.end = tk.Button(pane, text="Finish trial", command=self.close)
        self.end.pack(fill="x")
        self.readout = tk.Label(root, bg=BG, fg=FG, font=("Menlo", 14))
        self.readout.grid(row=2, column=0, columnspan=3, sticky="w", padx=10)
        self.measure = tk.Label(
            root,
            text="TOP RGB-D   /   select a visible surface",
            bg=BG,
            fg=ACCENT,
            font=("Menlo", 14),
        )
        self.measure.grid(row=3, column=0, columnspan=3, sticky="w", padx=10, pady=6)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.draw()
        self.readouts = [self.readout.cget("text")]
        self.editor.focus_set()
        self.capture = None
        if record:
            from cap_window import Capture

            root.update_idletasks()
            self.capture = Capture(self.folder, self.started)

    def log(self, event, **data):
        print(
            json.dumps(
                dict(
                    event=event, wall=time.monotonic() - self.started, sim=self.plant.d.time, **data
                )
            ),
            file=self.events,
        )

    def pick(self, event):
        D = self.studio.depth_mm
        h, w = D.shape
        u = int(event.x * w / self.size)
        v = int(event.y * h / self.height)
        if not (0 <= u < w and 0 <= v < h):
            return
        f = h / (2 * np.tan(np.deg2rad(self.plant.m.cam_fovy[0]) / 2))
        xyz = (
            self.origin
            + self.rotation @ np.array([(u - (w - 1) / 2) / f, ((h - 1) / 2 - v) / f, -1]) * D[v, u]
        )
        self.measure.config(text="TOP RGB-D   /   XYZ mm   " + str(np.round(xyz, 2)))
        self.log("pixel", uv=[u, v], xyz=xyz.tolist())

    def changed(self, event):
        if not self.editor.edit_modified():
            return
        self.editor.edit_modified(False)
        if not self.editing and self.editor.get("1.0", "end").strip():
            self.editing = True
            self.log("edit_begin", moving=bool(self.plan))
        if self.preview_job:
            self.root.after_cancel(self.preview_job)
        self.preview_job = self.root.after(120, self.preview)

    def preview(self):
        self.preview_job = None
        if self.plan:
            return
        text = self.editor.get("1.0", "end").strip()
        if not text:
            return
        tracks = []
        try:
            for side, robot in zip("LR", self.robots):
                rows = [l.split() for l in text.splitlines() if l.strip()]
                rows = [v[1:] for v in rows if v[0] == side]
                pts = [[*robot.start, 0]]
                if rows:
                    for n, row in enumerate(parse("\n".join(" ".join(v) for v in rows)), 1):
                        pts.append([*np.array(row.xyz) * 0.001, row.yaw, n])
                tracks.append(np.array(pts))
        except ValueError:
            return
        self.tracks = tracks
        self.index = 0
        self.draw()

    def draw(self):
        d = self.plant.d
        for cam, (widget, name), image in zip((1, 0, 2, None), self.views, self.studio.render(d)):
            image = image.resize((self.size, self.height))
            if cam is not None:
                paint(image, self.plant.m, d, cam, self.tracks, (self.index + 19) // 20)
            pen = ImageDraw.Draw(image)
            pen.text((8, 8), name, fill=ACCENT, stroke_width=2, stroke_fill=BG)
            widget.image = ImageTk.PhotoImage(image)
            widget.config(image=widget.image)
        self.origin = d.cam_xpos[0].copy() * 1000
        self.rotation = d.cam_xmat[0].reshape(3, 3).copy()
        lines = []
        for i, robot in enumerate(self.robots):
            q = self.plant.encoders(i)[0]
            h = robot.model
            h.qpos[:] = q
            mj.mj_forward(robot.m, h)
            site = h.site("tcp")
            pos = (site.xpos + robot.base) * 1000
            R = site.xmat.reshape(3, 3) @ robot.R0.T
            yaw = np.rad2deg(np.arctan2(R[1, 0], R[0, 0]))
            self.yaw[i] += (yaw - self.yaw[i] + 180) % 360 - 180
            lines.append(
                f"{'LR'[i]}  TCP mm {np.round(pos, 1)}   Yaw {self.yaw[i]:.1f}°   Grip {sum(q[7:]) * 1000:.1f} mm"
            )
        self.readout.config(text="\n".join(lines) + f"    Sim {d.time:.2f} s")

    def submit(self, event=None):
        if self.pending is not None:
            return "break"
        text = self.editor.get("1.0", "end").strip()
        if not text:
            return "break"
        self.log("submit", text=text, moving=bool(self.plan))
        if self.plan:
            # One immutable follow-up. Keep the active servo trajectory untouched.
            self.pending = text
            self.editor.configure(state="disabled")
            self.run.configure(text="QUEUED", state="disabled")
            self.log("queued")
        else:
            self.begin(text)
        return "break"

    def begin(self, text):
        # IK always starts at the actual encoder state at the batch boundary.
        self.log("check")
        self.status.config(text="Checking trajectory…")
        self.root.update_idletasks()
        try:
            self.plan = self.dual.compile(text)
        except (ValueError, np.linalg.LinAlgError) as exc:
            self.status.config(text=str(exc))
            self.log("rejected", reason=str(exc), text=text)
            return "break"
        self.tracks = planned(self.plan)
        file = f"plan-{len(self.frames)}.npy"
        np.save(self.folder / file, self.tracks)
        self.log("route", text=text, file=file, base=len(self.frames) - 1)
        self.editor.delete("1.0", "end")
        self.editing = False
        self.run.configure(text="Queue next ROUTE    ⌘ ↵")
        self.status.config(text="MOVING   /   enter next batch now")
        self.index = 0
        self.start = time.monotonic()
        self.root.after(1, self.tick)
        return "break"

    def tick(self):
        for _ in range(20):
            if self.index >= len(self.plan):
                break
            sample = self.plan[self.index]
            self.dual.step(sample)
            self.index += 1
        self.draw()
        self.frames.append(self.plant.d.qpos.copy())
        self.readouts.append(self.readout.cget("text"))
        self.frame_times.append(time.monotonic() - self.started)
        if self.index < len(self.plan):
            rows = f"L {sample[0][0][0]}   R {sample[1][0][0]}"
            suffix = "QUEUED" if self.pending else "enter next"
            self.status.config(text=f"MOVING   {rows}   /   {suffix}")
            self.root.after(
                max(1, round(1000 * (self.start + self.index * DT - time.monotonic()))), self.tick
            )
        else:
            self.plan = []
            self.editor.configure(state="normal")
            self.run.configure(text="Run ROUTE    ⌘ ↵", state="normal")
            self.log("ready")
            if self.pending is not None:
                text, self.pending = self.pending, None
                self.begin(text)
            else:
                self.status.config(text="READY   /   enter next segment")
                self.preview()

    def close(self):
        self.log("finish", interrupted=bool(self.plan))
        if self.capture:
            self.capture.close()
        self.events.close()
        (self.folder / "readouts.json").write_text(json.dumps(self.readouts))
        np.save(self.folder / "frame_times.npy", self.frame_times)
        np.save(self.folder / "frames.npy", self.frames)
        (self.folder / "score.json").write_text(json.dumps(self.plant.result(), indent=2))
        self.studio.ctx.release()
        self.root.destroy()
