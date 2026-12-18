"""Use the clock of the successful send action, before waiting for Sky."""

import json
import time
from pathlib import Path


def confirm_send(folder, prompt, sent_at):
    """Call only after Sky confirms the pending send by entering Working."""
    folder = Path(folder)
    origin = float((folder / "clock.txt").read_text())
    now = time.monotonic()
    if not origin <= sent_at <= now or not prompt.strip():
        raise ValueError("Invalid send timestamp or empty prompt")
    record = dict(wall=sent_at - origin, confirmed=now - origin, prompt=prompt)
    with (folder / "sky.json").open("x") as fp:
        json.dump(record, fp, ensure_ascii=False, indent=2)
    (folder / "prompt.txt").write_text(prompt)
