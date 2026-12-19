"""Evaluate completed trials only. Do not expose any of this to the operator."""

import json
import sys
from pathlib import Path

from scene import MOVES, mix, permute, solved


def distance(scramble):
    goal = solved()
    keys = tuple(goal)
    source = mix(scramble)
    target = tuple(source[k] for k in keys)
    # Precompute the four facelet permutations. Bidirectional search isn't needed
    # because the benchmark generates at most six turns.
    indices = dict(zip(keys, range(len(keys)), strict=True))
    perms = []
    for m in MOVES:
        shifted = permute(indices, m)
        perms.append([shifted[k] for k in keys])
    frontier = {tuple(goal.values())}
    seen = set(frontier)
    for depth in range(len(scramble) + 1):
        if target in frontier:
            return depth
        frontier = {
            tuple(state[k] for k in perm) for state in frontier for perm in perms
        } - seen
        seen.update(frontier)
    raise ValueError("Invalid scramble")


def audit(folder):
    path = folder / "score.json"
    events = (folder / "events.jsonl").read_text().splitlines()
    if not events or json.loads(events[-1])["event"] != "finish":
        raise ValueError("Trial not finished")
    score = json.loads(path.read_text())
    n = distance(score["scramble"])
    commands = score["moves"]
    complete = bool(
        score["success"]
        and score.get("placed")
        and mix(score["scramble"] + commands) == solved()
    )
    result = {
        "metric": "quarter turns on U and R",
        "minimum": n,
        "commanded": len(commands),
        "solved_and_placed": complete,
        "optimal": complete and len(commands) == n,
    }
    (folder / "optimality.json").write_text(json.dumps(result, indent=2))
    return result


if __name__ == "__main__":
    print(audit(Path(sys.argv[1])))
