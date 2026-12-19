"""Fetch the tested Galaxea geometry directly from its upstream revision."""

from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parent
URL = "https://raw.githubusercontent.com/userguide-galaxea/robot_descriptions/a19269bcff8c7924dbdf205184f2934f835d60b8/"


def fetch(row):
    digest, name = row.split()
    dest = ROOT / name
    if dest.exists():
        if sha256(dest.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Unexpected local file, refusing to overwrite {dest}")
        return
    src = (
        "r1lite_description/urdf_r1lite_2025.urdf"
        if name == "lite.urdf"
        else "a1x_description/" + name
    )
    with urlopen(URL + src, timeout=45) as response:
        data = response.read()
    if sha256(data).hexdigest() != digest:
        raise ValueError(f"Checksum mismatch for {src}")
    dest.parent.mkdir(exist_ok=True)
    with dest.open("xb") as stream:
        stream.write(data)


if __name__ == "__main__":
    with ThreadPoolExecutor(4) as pool:
        list(pool.map(fetch, (ROOT / "assets.sha256").read_text().splitlines()))
    print("Robot model and mesh checksums verified.")
