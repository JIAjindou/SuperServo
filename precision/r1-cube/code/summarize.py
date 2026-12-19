"""Analyze elapsed wall time without treating unobserved activity as reasoning time."""

import json
import sys
from pathlib import Path

from audit_moves import audit


def report(folder):
    result = audit(folder)
    start = json.loads((folder / "sky.json").read_text())["wall"]
    events = [
        json.loads(line) for line in (folder / "events.jsonl").read_text().splitlines()
    ]
    motion = 0
    active = None
    segments = []
    for ev in events:
        if ev["event"] == "action":
            active = ev
        if ev["event"] in ("ready", "fault", "finish") and active:
            duration = ev["wall"] - active["wall"]
            motion += duration
            segments.append(
                {
                    "move": active["move"],
                    "start_s": active["wall"] - start,
                    "duration_s": duration,
                }
            )
            active = None
    total = events[-1]["wall"] - start
    result.update(
        total_s=total,
        sim_s=events[-1]["sim"],
        execution_wall_s=motion,
        other_wall_s=total - motion,
        segments=segments,
    )
    (folder / "timing.json").write_text(json.dumps(result, indent=2))
    (folder / "route.txt").write_text(
        "\n\n".join(e.get("route", "Inspect") for e in events if e["event"] == "plan")
        + "\n"
    )
    print(result)


if __name__ == "__main__":
    report(Path(sys.argv[1]))
