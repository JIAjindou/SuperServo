#!/bin/zsh
set -eu
cd "$(dirname "$0")"
if [[ ! -f ../work/tk_capture.dylib || tk_capture.m -nt ../work/tk_capture.dylib ]]; then
  clang -fobjc-arc -framework Cocoa -dynamiclib tk_capture.m -o ../work/tk_capture.dylib
fi
exec ../work/tkenv/bin/python console3d.py --task narrow_pen_holder --trial --mode NDO --route --lock-1x --no-depth
