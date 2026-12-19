"""Offline mechanical validation only. Never pass scramble or audit data to Sky."""

import json
from itertools import product
from pathlib import Path

from run import Trial, solved


def tests():
    out = []
    for order, a, b in product(("UR", "RU"), (" ", "'"), (" ", "'")):
        seq = [(order[0] + a).strip(), (order[1] + b).strip()]
        offset = (-1) ** len(out) * 0.006
        s = Trial(seq, offset)
        try:
            s.lift()
            angles = []
            for face in reversed(seq):
                move = face[0] if len(face) == 2 else face + "'"
                angle = float(s.turn(move))
                assert abs(angle - (90 if len(move) == 2 else -90)) < 1
                angles.append(angle)
            assert (
                s.state == solved()
                and not s.hits
                and s.actual_margin > 0
                and s.zmin > 0.10
            )
            out.append(
                {
                    "scramble": seq,
                    "offset": offset,
                    "angles": angles,
                    "min_height": s.zmin,
                    "margin": s.actual_margin,
                }
            )
            # Gravity sanity check: release the last hand with no support.
            s.move(s.holder, g=0.045)
            assert s.d.qpos[18] < 0.06
        finally:
            s.close()
    Path("results").mkdir(exist_ok=True)
    Path("results/mechanics.json").write_text(json.dumps(out, indent=2))
    print("Checks passed", len(out))


if __name__ == "__main__":
    tests()
