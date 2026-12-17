"""Optional regeneration from a local checkout of the original X5 experiment archive."""
import argparse
import csv
import gzip
import hashlib
import io
from pathlib import Path

import numpy as np


def extract(trial, files, folder):
    key = Path(trial["repository_video_path"]).stem
    raw = files[key, "trajectory.csv.gz"].read_bytes()
    with files[key, "control_error.csv"].open(encoding="utf-8-sig", newline="") as stream:
        ref = list(csv.DictReader(stream))
    if [r["arm"] for r in ref] != ["L", "R"]:
        raise ValueError(key)
    cols = [f"{arm}_tcp_{kind}_pos_{axis}" for kind in ("actual", "desired")
            for arm in "LR" for axis in "xyz"]
    with gzip.open(io.BytesIO(raw), "rt") as stream:
        names = stream.readline().strip().split(",")
        data = np.loadtxt(stream, delimiter=",", usecols=[names.index(k) for k in cols])
    positions = data.reshape(-1, 2, 2, 3)
    if len(positions) != int(trial["samples"]):
        raise ValueError(key)
    error = 1000 * np.linalg.norm(positions[:, 0] - positions[:, 1], axis=2)
    np.testing.assert_allclose(np.sqrt(np.mean(error**2, axis=0)),
                               [float(r["tcp_rmse_mm"]) for r in ref], atol=1e-6)
    (folder / "errors" / (key + ".bin.gz")).write_bytes(
        gzip.compress(error.astype("<f4").tobytes(), mtime=0))
    return [dict(id=key, source_sha256=hashlib.sha256(raw).hexdigest(), **r) for r in ref]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Directory containing both X5 archive trees")
    parser.add_argument("output", type=Path, help="New directory for the compact traces")
    args = parser.parse_args()
    files = {}
    for name in ("trajectory.csv.gz", "control_error.csv"):
        for path in args.archive.rglob(name):
            if path.parent.suffix != ".data":
                continue
            k = path.parent.stem, name
            if k in files:
                raise ValueError(f"Duplicate input: {k}")
            files[k] = path
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "errors").mkdir()
    with Path(__file__).with_name("trial_index.csv").open(encoding="utf-8-sig") as stream:
        data = [arm for row in csv.DictReader(stream) for arm in extract(row, files, args.output)]
    with (args.output / "tracking.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(data[0]))
        writer.writeheader()
        writer.writerows(data)


if __name__ == "__main__":
    main()

