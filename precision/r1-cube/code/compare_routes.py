"""Offline comparison. Hold the operator's submitted rows constant across conditions."""

import json
import sys
from pathlib import Path

from inspection import scan
from run import Trial, solved
from waypoints import compile_text


def rerun(folder, rate, seed, limit_roll=None):
    score = json.loads((folder / "score.json").read_text())
    s = Trial(score["scramble"], rate=rate, seed=seed, limit_roll=limit_roll)
    turns = []
    try:
        for e in map(json.loads, (folder / "events.jsonl").read_text().splitlines()):
            if e["event"] != "plan":
                continue
            if e["actions"] == ["Inspect"]:
                scan(s)
                continue
            actions, groups = compile_text(s, e["route"])
            for move, group in zip(actions, groups, strict=True):
                if move == "Reposition":
                    s.execute(group)
                elif move in ("Approach", "Lift"):
                    s.lift(group)
                elif move == "Place":
                    s.place(group)
                else:
                    turns.append(float(s.turn(move, group)))
        return {
            "rate": rate,
            "roll_cap": limit_roll,
            "peak_speed_fraction": s.peak_speed,
            "seed": seed,
            "sim_s": s.d.time,
            "table": s.table_ok(),
            "solved": s.state == solved(),
            "angles": turns,
            "arm_contacts": list(s.hits),
            "min_margin_rad": s.actual_margin,
            "min_height_before_place_m": s.zmin,
            "final_xyz_mm": (s.d.qpos[16:19] * 1000).tolist(),
        }
    finally:
        s.close()


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    profile = json.loads((folder / "score.json").read_text())
    rows = [
        rerun(folder, r, seed)
        for r, seed in [(1, None), (2, None), (2, profile["seed"])]
    ]
    (folder / "comparison.json").write_text(json.dumps(rows, indent=2))
    assert abs(rows[-1]["sim_s"] - profile["sim"]) < 1e-6
    print([(r["rate"], r["seed"], r["sim_s"], r["table"], r["solved"]) for r in rows])
