"""Verify the three archived suites without a GPU, simulator or model API."""
from pathlib import Path
from collections import Counter, defaultdict
from statistics import mean
import csv
import gzip
import hashlib
import math
import struct

ROOT = Path(__file__).resolve().parent


def read(path):
    with (ROOT / path).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def check(condition, message):
    if not condition:
        raise ValueError(message)


def panda():
    archive = ROOT / "panda/experiments"
    carry = archive / "carry-ndo/2026-12-16"
    rows = read(carry / "all_trials.csv")
    check(len(rows) == 12, "Carry trial count")
    distances = defaultdict(list)
    for folder in (archive / "skydive-2026-12-16", carry):
        for sample in read(folder / "samples.csv"):
            if sample["moving"] == "1":
                squared = sum((float(sample[f"tcp_{axis}_m"]) - float(sample[f"ref_{axis}_m"]))**2
                              for axis in "xyz")
                distances[sample["run"]].append(squared)
    for row in rows:
        rmse = 1000 * math.sqrt(mean(distances[row["run"]]))
        check(abs(rmse - float(row["motion_rmse_mm"])) < .00051, row["run"])
    for group in read(carry / "summary.csv"):
        mode = group["mode"]
        trials = [r for r in rows if r["mode"] == mode]
        check(len(trials) == 3, mode)
        metrics = {}
        for key in ("wall_s", "final_error_mm", "motion_rmse_mm"):
            avg = mean(float(t[key]) for t in trials)
            metrics[key] = avg
            check(abs(avg - float(group["mean_" + key])) < 0.0006, (mode, key))
        print(f"  Carry {mode:>3}: {metrics['motion_rmse_mm']:.3f} mm motion RMSE")
    for task in ("payload", "precision"):
        folder = archive / (task + "-route/2026-12-16-end-to-end-3x")
        trials = read(folder / "formal.csv")
        check({r["mode"] for r in trials} == {"PD", "FF", "CTC", "NDO"}, task)
        plans = read(folder / "waypoints.csv")
        for row in trials:
            check(any(w["run"] == row["run"] for w in plans), row["run"])
        print(f"  {task}: {len(trials)} independent routes")
    gate = read(archive / "dynamic-route/2026-12-16-blind/validation.csv")
    check({r["condition"] for r in gate} == {"rise", "static"}, "Missing gate condition")
    print("  Dynamic conditions:", len(gate))


def precision():
    for suite, size in (("conveyor-bin", 8), ("pin-insertion", 24), ("double-dowel", 4)):
        rows = read(f"precision/{suite}/reference/metrics.csv")
        check(len(rows) == size, suite)
        groups = defaultdict(dict)
        for row in rows:
            if row.get("test") == "desktop":
                continue
            key = (row.get("layout", "-"), row.get("clearance_mm", "-"))
            groups[key][row["controller"]] = row["success"]
        for key, group in groups.items():
            check(set(group) == {"PD", "PD + FF", "CTC", "CTC + NDO"}, (suite, key))
            print(f"  {suite} layout/gap {key}:",
                  ", ".join(k for k, v in group.items() if v == "True") or "none")


def x5():
    index = read("x5/trial_index.csv")
    tracking = read("x5/tracking.csv")
    ref = {(r["id"], r["arm"]): r for r in tracking}
    check(len(ref) == len(tracking) == 110, "X5 arm count")
    groups = defaultdict(set)
    ids = set()
    for trial in index:
        key = Path(trial["repository_video_path"]).stem
        groups[trial["group"]].add(trial["method"])
        ids.add(key)
        buf = gzip.decompress((ROOT / "x5/errors" / (key + ".bin.gz")).read_bytes())
        n = int(trial["samples"])
        check(len(buf) == 8*n, key)
        sums = [0., 0.]
        peaks = [0., 0.]
        squares = [0., 0.]
        for left, right in struct.iter_unpack("<ff", buf):
            for i, value in enumerate((left, right)):
                sums[i] += value
                squares[i] += value*value
                peaks[i] = max(peaks[i], value)
        for i, arm in enumerate("LR"):
            row = ref[key, arm]
            check(n == int(row["samples"]), key)
            for kind, value in (("mean", sums[i]/n), ("peak", peaks[i]), ("rmse", math.sqrt(squares[i]/n))):
                expected = float(row["tcp_" + kind + "_mm"])
                check(math.isclose(value, expected, abs_tol=1e-6, rel_tol=1e-6), (key, arm, kind))
    check(len(ids) == len(index) == 55 and len(groups) == 11, "X5 trial count")
    check(all(len(methods) == 5 for methods in groups.values()), "X5 method coverage")
    print("  55 trials, 110 arm traces. Live outcomes:", dict(Counter(r["live_reason"] for r in index)))


if __name__ == "__main__":
    for line in (ROOT / "SHA256SUMS").read_text().splitlines():
        digest, name = line.split("  ", 1)
        check(hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == digest, name)
    for suite in (panda, precision, x5):
        print(suite.__name__)
        suite()
    print("All archive checks passed.")

