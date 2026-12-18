"""Replay the recorded two-batch ROUTE or launch a fresh dual-Panda console."""

import argparse
import csv
import json
import math
import shutil
import sys
from datetime import datetime
from pathlib import Path

CODE = Path(__file__).resolve().parent
SHARED = CODE.parents[1] / "conveyor-bin" / "code"
sys.path[1:1] = [str(SHARED), str(SHARED / "payload-route")]


def prepare():
    source = CODE.parents[2] / "panda/models/franka_emika_panda"
    target = SHARED / "models/franka_emika_panda"
    if not target.exists():
        shutil.copytree(source, target)


def replay(folder):
    from dual_run import Dual

    sim = Dual()
    plant = sim.plant
    batches = (CODE.parent / "route.txt").read_text().strip().split("\n\n")
    folder.mkdir(parents=True)
    with (folder / "audit.csv").open("w", newline="") as stream:
        log = csv.writer(stream)
        log.writerow(["sim_s", "batch", "turn_deg", "gap_mm", "bottle_contact", "cap_contact"])
        for number, batch in enumerate(batches, 1):
            for sample in sim.compile(batch):
                sim.step(sample)
                log.writerow(
                    [
                        round(plant.d.time, 3),
                        number,
                        round(math.degrees(plant.angle), 4),
                        round(1000 * plant.gap, 4),
                        plant.holding,
                        plant.gripping,
                    ]
                )
    score = dict(plant.result(), sim_s=round(plant.d.time, 3))
    report = json.dumps(score, indent=2)
    (folder / "score.json").write_text(report + "\n")
    print(report)
    if not score["success"]:
        raise SystemExit("The recorded route did not pass the lift and release checks.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--ui", action="store_true", help="Start an empty interactive console")
    mode.add_argument(
        "--sky", action="store_true", help="Start the console with macOS window capture"
    )
    args = parser.parse_args()
    if args.sky and sys.platform != "darwin":
        parser.error("Window capture requires macOS. Use --ui for the console alone.")
    prepare()
    folder = CODE / "results" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    print("Output:", folder, flush=True)
    if args.ui or args.sky:
        import tkinter as tk

        from cap_console import Console

        root = tk.Tk()
        Console(root, folder, record=args.sky)
        root.mainloop()
    else:
        replay(folder)


if __name__ == "__main__":
    main()
