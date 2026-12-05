#!/bin/sh
# Robustness sweep: one line per case. Run from this folder (hardcode/sim) with the sim venv's python.
PY=${PY:-python}
run() { printf '%-34s' "$*"; PYTHONIOENCODING=utf-8 $PY sim_run.py --quiet "$@" | grep -v paths | tr '\n' ' '; echo; }
run
run spdK=0.85
run spdK=1.15
run spdKR=0.95
run spdKR=1.05
run encK=0.97
run encK=1.03
run gyroK=0.98
run gyroK=1.02
run bias=2
run noise=60
run tau=0.1
run track=95
run --off 0,6,0
run --off 0,-6,0
run --off 10,0,4
run --off -10,0,-4
run seed=7 noise=40 spdKR=0.97 encK=1.02 gyroK=0.99
