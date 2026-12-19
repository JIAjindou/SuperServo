"""Time scaling audit on one recorded operator plan. Does not invoke Sky."""

import json
import sys
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path

from compare_routes import rerun


def test(item):
    folder, rate, seed, cap = item
    try:
        with redirect_stdout(StringIO()):
            result = rerun(folder, rate, seed, cap)
        result["pass"] = bool(
            result["solved"]
            and result["table"]
            and result["min_margin_rad"] > 0
            and result["min_height_before_place_m"] > 0.1
            and not result["arm_contacts"]
            and result["peak_speed_fraction"] <= 1
        )
    except (ValueError, RuntimeError) as error:
        result = {
            "roll_cap": cap,
            "rate": rate,
            "seed": seed,
            "pass": False,
            "fault": str(error),
        }
    return result


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor

    folder = Path(sys.argv[1])
    initial = json.loads((folder / "score.json").read_text())["seed"]
    cap = None if sys.argv[2] == "uniform" else float(sys.argv[2])
    cases = [(folder, float(rate), initial, cap) for rate in sys.argv[3:]]
    with (
        ProcessPoolExecutor(max_workers=3) as pool,
        (folder / "sweep.jsonl").open("a") as fp,
    ):
        for result in pool.map(test, cases):
            print(json.dumps(result), file=fp, flush=True)
            print(
                result["rate"],
                result["seed"],
                result["pass"],
                result.get("fault", ""),
                round(result.get("sim_s", 0), 3),
                round(result.get("peak_speed_fraction", 0), 3),
                flush=True,
            )
