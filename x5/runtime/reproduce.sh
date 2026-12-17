#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
py="${PYTHON:-work/tkenv/bin/python}"
for check in test_egg_checker test_tube_lifts test_jog_hold test_speed test_ndo test_full_route; do
  "$py" "studio/$check.py"
done
