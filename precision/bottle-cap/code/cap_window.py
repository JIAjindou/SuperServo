"""Capture this process's own macOS Tk window only, including the editor."""

import ctypes as c
import os
import threading
import time

from PIL import Image


class Rect(c.Structure):
    _fields_ = [("coords", c.c_double * 4)]


def grabber():
    a = c.CDLL("/System/Library/Frameworks/CoreGraphics.framework/CoreGraphics")
    p, i, z = c.c_void_p, c.c_int, c.c_size_t

    def fn(name, ret, *args):
        f = getattr(a, name)
        f.restype = ret
        f.argtypes = args
        return f

    ls = fn("CGWindowListCopyWindowInfo", p, i, i)(1, 0)
    ids = []
    release = fn("CFRelease", None, p)
    for j in range(fn("CFArrayGetCount", z, p)(ls)):
        w = fn("CFArrayGetValueAtIndex", p, p, z)(ls, j)

        def num(key, w=w):
            r = i()
            v = fn("CFDictionaryGetValue", p, p, p)(w, p.in_dll(a, key))
            if v:
                fn("CFNumberGetValue", c.c_bool, p, i, p)(v, 3, c.byref(r))
            return r.value

        if num("kCGWindowOwnerPID") == os.getpid() and num("kCGWindowLayer") == 0:
            ids.append(num("kCGWindowNumber"))
    release(ls)
    if len(ids) != 1:
        raise RuntimeError("Expected exactly one application window")
    capture = fn("CGWindowListCreateImage", p, Rect, i, i, i)
    null = Rect.in_dll(a, "CGRectNull")
    width, height, stride = [fn("CGImageGet" + k, z, p) for k in ("Width", "Height", "BytesPerRow")]
    provider = fn("CGImageGetDataProvider", p, p)
    copy = fn("CGDataProviderCopyData", p, p)
    data = fn("CFDataGetBytePtr", p, p)

    def grab():
        image = capture(null, 8, ids[0], 9)
        if not image:
            raise RuntimeError("Window unavailable")
        buf = copy(provider(image))
        try:
            raw = c.string_at(data(buf), stride(image) * height(image))
            return Image.frombytes(
                "RGB", (width(image), height(image)), raw, "raw", "BGRX", stride(image), 1
            )
        finally:
            release(buf)
            release(image)

    return grab


class Capture:
    def __init__(self, folder, started):
        self.folder = folder / "window"
        self.folder.mkdir()
        self.started = started
        self.stop = threading.Event()
        self.grab = grabber()
        self.thread = threading.Thread(target=self.record, daemon=True)
        self.thread.start()

    def record(self):
        with (self.folder / "times.txt").open("w", buffering=1) as times:
            n = 0
            while not self.stop.is_set():
                start = time.monotonic()
                try:
                    im = self.grab()
                except Exception as error:
                    (self.folder / "error.txt").write_text(str(error))
                    return
                stamp = time.monotonic() - self.started
                im.save(self.folder / f"{n:06}.jpg", quality=94, subsampling=0)
                print(stamp, file=times)
                n += 1
                self.stop.wait(max(0, 0.04 - (time.monotonic() - start)))

    def close(self):
        self.stop.set()
        self.thread.join()


def export(folder):
    """Export the unedited window plus the exact sent prompt, elapsed time and nothing else."""
    import bisect
    import json
    import math
    from pathlib import Path

    import imageio_ffmpeg as ff
    from PIL import ImageDraw, ImageFont

    folder = Path(folder)
    meta = json.loads((folder / "sky.json").read_text())
    start = meta["wall"]
    last = json.loads((folder / "events.jsonl").read_text().splitlines()[-1])
    if last["event"] != "finish":
        raise ValueError("Missing finish")
    end = last["wall"]
    src = folder / "window"
    stamps = list(map(float, (src / "times.txt").read_text().splitlines()))
    if (src / "error.txt").exists() or stamps[0] > start or stamps[-1] < end - 0.3:
        raise ValueError("Incomplete window capture")

    def read(i):
        with Image.open(src / f"{i:06}.jpg") as image:
            return image.convert("RGB")

    first = bisect.bisect_right(stamps, start) - 1
    width, height = read(first).size
    width += width % 2
    font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 19)
    title = ImageFont.truetype("/System/Library/Fonts/Menlo.ttc", 16)
    rows = []
    for paragraph in meta["prompt"].splitlines():
        line = ""
        for word in paragraph.split(" "):
            attempt = (line + " " + word) if line else word
            if font.getlength(attempt) > width - 50 and line:
                rows.append(line)
                line = word
            else:
                line = attempt
        rows.append(line)
    top = 56 + 26 * len(rows)
    canvas = Image.new("RGB", (width, top + height + height % 2), "#0e1926")
    g = ImageDraw.Draw(canvas)
    g.text((22, 12), "SKYDIVE   /   PROMPT", font=title, fill="#60f2d9")
    for j, line in enumerate(rows):
        g.text((22, 41 + j * 26), line, font=font, fill="#eaf2fc")
    fps = 25
    enc = ff.write_frames(
        str(folder / "skydive.mp4"),
        canvas.size,
        fps=fps,
        codec="libx264",
        macro_block_size=2,
        output_params=["-crf", "16", "-preset", "veryfast", "-movflags", "+faststart"],
    )
    enc.send(None)
    prev = -1
    try:
        for k in range(math.ceil((end - start) * fps)):
            i = bisect.bisect_right(stamps, start + k / fps) - 1
            if i != prev:
                canvas.paste(read(i), (0, top))
                prev = i
            g.rectangle((width - 145, 0, width, 38), fill="#0e1926")
            g.text(
                (width - 103, 12),
                f"{k // 1500:02d}:{k // 25 % 60:02d}.{k % 25 * 4:02d}",
                font=title,
                fill="#60f2d9",
            )
            if k in (0, int(15 * fps), math.ceil((end - start) * fps) - 1):
                canvas.save(folder / f"window-{k}.png")
            enc.send(canvas.tobytes())
    finally:
        enc.close()


if __name__ == "__main__":
    import sys

    export(sys.argv[1])
