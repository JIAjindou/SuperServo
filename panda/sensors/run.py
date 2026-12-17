"""Replay a recorded plan or open the calibrated RGB-D planning interface."""
import argparse
import csv
import json
from dataclasses import replace
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
TASKS = ("carry", "payload", "precision", "dynamic")


def replay(task, scene):
    import numpy as np
    from cameras import models_for
    from live import Live
    from route import parse

    model = models_for(task)["NDO"]
    model.site("tcp").rgba[3] = 0
    sim = Live(model, mode="NDO", task=task, gate_rise_s=1.35)
    plan = (HERE / "plans" / (task + ".txt")).read_text()
    sim.submit([replace(p, seconds=p.seconds / 10) for p in parse(plan, joint=True)])
    with (HERE / "summary.csv").open(encoding="utf-8-sig", newline="") as f:
        row = next(r for r in csv.DictReader(f) if r["task"] == task)
    steps = round(float(row["score_sim_s"]) / sim.dt)
    for _ in range(steps):
        sim.step()
        if sim.error:
            raise RuntimeError(sim.error)
    # Read simulated object pose only after execution, for offline scoring.
    target = np.array(scene["goal"] + [205])
    error = np.linalg.norm(sim.d.body("cube").xpos * 1000 - target)
    duration = sim.route_n * sim.dt
    print(f"{task:10} {duration:.3f} s   {error:.3f} mm   recorded {row['outcome']}", flush=True)
    np.testing.assert_allclose(duration, float(row["exec_sim_s"]), atol=1e-6)
    np.testing.assert_allclose(error, float(row["final_error_mm"]), atol=0.02)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", nargs="?", choices=TASKS)
    parser.add_argument("--ui", action="store_true")
    args = parser.parse_args()
    if not args.task:
        if args.ui:
            parser.error("choose a task for --ui")
        for task in TASKS:
            subprocess.run([sys.executable, __file__, task], check=True)
        return

    import reach
    reach.ROOT = HERE.parent
    task = args.task
    scene = json.loads((HERE / "layouts.json").read_text()).get(task, dict(goal=[490, 200]))
    if task in ("precision", "payload"):
        __import__(task + "_layout").install(scene)
    if not args.ui:
        replay(task, scene)
        return
    import console3d as gui
    root = gui.tk.Tk()
    ui = gui.Desk(root, mode="NDO", trial=True, task=task, route=True, joint=True,
                  realtime_factor=0.08 if task == "dynamic" else 1., gate_rise_s=1.35)
    ui.speed.delete(0, "end")
    ui.speed.insert(0, "10")
    ui.speed.config(state="readonly", readonlybackground=gui.BG)
    root.protocol("WM_DELETE_WINDOW", ui.close)
    root.mainloop()


if __name__ == "__main__":
    main()
