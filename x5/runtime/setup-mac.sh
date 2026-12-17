#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
for cmd in python3.11 clang ffmpeg ffprobe; do
  command -v "$cmd" >/dev/null || { echo "Missing $cmd. See README.md." >&2; exit 1; }
done
python3.11 -m venv work/tkenv
work/tkenv/bin/python -c 'import tkinter; print("Tk", tkinter.TkVersion)'
work/tkenv/bin/python -m pip install -r requirements.txt
clang -fobjc-arc -framework Cocoa -dynamiclib studio/tk_capture.m -o work/tk_capture.dylib
echo "Ready. Run ./reproduce.sh or open a studio/Run-*.command launcher."
