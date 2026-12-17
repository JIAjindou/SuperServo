"""Run headless checks and compare the 500 Hz Panda simulations to the reference."""
import csv
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent


def compare(file, keys, numeric):
    def rows(folder):
        with ((ROOT.parent if folder == "reference" else ROOT) / folder / file).open(newline="") as stream:
            return list(csv.DictReader(stream))
    new, ref = rows("results"), rows("reference")
    if len(new) != len(ref) or not ref:
        raise ValueError(file)
    for a, b in zip(new, ref):
        for k in keys:
            if a[k] != b[k]:
                raise ValueError((file, k, a, b))
        for k in numeric:
            if not math.isclose(float(a[k]), float(b[k]), abs_tol=0.01):
                raise ValueError((file, k, a, b))
    print(f"{file}: {len(new)} rows matched")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("Run without -O so regression assertions stay enabled")
    (ROOT / "results").mkdir(exist_ok=True)
    for script in ("check_dynamic_timing", "check_ndo", "check_live", "carry",
                   "benchmark_tasks", "dynamic_test"):
        print(script, flush=True)
        subprocess.run([sys.executable, script + ".py"], cwd=ROOT, check=True)
    compare("tasks.csv", ["task", "mode", "force_N", "success"], ["rmse_mm", "placement_mm"])
    compare("dynamic.csv", ["mode", "rise_mm", "delay_s", "edits", "hit", "success"], [])

