"""Install the bundled Menagerie snapshot and unpack the frozen commands."""
import gzip, shutil
from pathlib import Path

base = Path(__file__).resolve().parent
source = base.parents[2] / 'panda/models/franka_emika_panda'
for home in [base, base / 'payload-route']:
    target = home / 'models/franka_emika_panda'
    if not target.exists():
        shutil.copytree(source, target)
for src in (base.parent/'data').glob('*/*.csv.gz'):
    dest=src.with_suffix('')
    if not dest.exists():
        with gzip.open(src,'rb') as a, dest.open('xb') as b:shutil.copyfileobj(a,b)
