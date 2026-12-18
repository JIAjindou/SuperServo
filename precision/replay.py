"""Run a physics replay in a fresh output directory."""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import subprocess
import sys

BASE = Path(__file__).resolve().parent
PIN = {"5": "1797424505630106000", "4": "1797425262672345000", "6": "1797425416433153000"}
SUITES = {"pin": "pin-insertion", "double": "double-dowel", "belt": "conveyor-bin", "cap": "bottle-cap"}


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def compare(name, layout, dest):
    archive = rows(BASE / SUITES[name] / "reference/metrics.csv")
    reference = {r["controller"]: r for r in archive if
                 r.get("test") != "desktop" and r.get("layout", layout) == layout and
                 r.get("clearance_mm", "0.1") == "0.1"}
    results = rows(dest / ("metrics.csv" if name == "double" else "paired.csv"))
    if len(results) != 4 or len(reference) != 4 or {r["controller"] for r in results} != set(reference):
        raise ValueError("Incomplete four-controller comparison")
    different = []
    field = "tcp_rmse_mm" if name == "double" else "rmse_mm"
    for r in results:
        mode = r["controller"]
        expected = reference[mode]
        if name == "belt":
            success = str(r["hexagon"] == r["octagon"] == "True")
        else:
            success = r["success"]
        if success != expected["success"]:
            different.append(mode)
        print(f"{mode:10} seated/placed={success:5} archive={expected['success']:5}  "
              f"TCP RMSE (mm) {float(r[field]):.5f} vs {float(expected[field]):.5f}")
    if different:
        raise SystemExit("Outcome differs from archive: " + ", ".join(different))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=SUITES)
    parser.add_argument("--layout", choices=PIN, default="5", help="Octagonal pin layout")
    args = parser.parse_args()
    if not __debug__:
        parser.error("Assertions must be enabled for reference checks")
    code = BASE / SUITES[args.case] / "code"
    if args.case == "cap":
        subprocess.run([sys.executable, "run.py"], cwd=code, check=True)
        return
    dest = code / "results" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    print("Output:", dest, flush=True)

    def run(*cmd):
        subprocess.run([sys.executable, *cmd], cwd=code, check=True)

    run("prepare.py")
    if args.case == "pin":
        src = "../data/" + PIN[args.layout]
        run("paired_pin.py", src, dest, "--clearance-mm", "0.1")
        run("pin_pair_audit.py", dest, src)
    elif args.case == "double":
        src = "../data/1797429471009666000"
        run("double_guarded.py", src, dest, "--clearance-mm", "0.1")
        run("double_report.py", src, dest)
    else:
        run("compare_bin.py", "../data/route", "1", dest)
    compare(args.case, args.layout, dest)


if __name__ == "__main__":
    main()

