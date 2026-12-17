"""Replay the eight independently planned 3x routes, one isolated layout per process."""
from pathlib import Path
import csv
import json
import math
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def run(task, path, trial):
    from cameras import models_for
    from live import Live
    from route import Point
    sys.path.insert(0, str(path / "tools"))
    import scene_variant

    key = trial["run"]
    scene = json.loads((path / "allocation.json").read_text())["runs"][key]
    scene_variant.install(scene)
    mode = trial["mode"]
    assert scene["mode"] == mode
    model = models_for(task)[mode]
    sim = Live(model, mode, task=task)
    commands = [r for r in read(path / "waypoints.csv") if r["run"] == key]
    assert all(int(r["revision_no"]) == 0 for r in commands)
    sim.submit([Point(tuple(float(r[axis + "_mm"]) for axis in "xyz"),
                      float(r["scaled_seconds"]), r["action"]) for r in commands])
    while sim.curve is not None and not sim.error and sim.d.time < 60:
        sim.step()
    if sim.error or sim.curve is not None:
        raise RuntimeError(sim.error or "Simulation timed out")
    value = (sim.route_sse / sim.route_n) ** .5
    expected = float(trial["route_rmse_mm"])
    print(f"{key:10} {mode:3}  {sim.d.time:.3f} s   TCP RMSE {value:.6f} mm   archived {expected:.6f} mm")
    if not math.isclose(value, expected, abs_tol=.01) or abs(sim.d.time - float(trial["execution_sim_s"])) > .0021:
        raise ValueError("Replay differs from recorded reference")


if __name__ == "__main__":
    for task in ("precision", "payload"):
        path = ROOT.parent / "experiments" / (task + "-route") / "2026-12-16-end-to-end-3x"
        for row in read(path / "formal.csv"):
            if len(sys.argv) == 1:
                subprocess.run([sys.executable, __file__, row["run"]], check=True)
            elif row["run"] == sys.argv[1]:
                run(task, path, row)
                sys.exit(0)
    if len(sys.argv) != 1:
        sys.exit("Unknown run ID")

