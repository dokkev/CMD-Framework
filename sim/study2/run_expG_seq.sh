#!/usr/bin/env bash
# SiT Study 2 Experiment G, sequential tuning (GPU). Stage 1: SDF resolution x substeps for C and F at 64 worlds.
cd "$(dirname "$0")/.."
OUT=../report/SiT/data/study2_expG_seq.json
g() { timeout 1500 nice uv run python study2/expG_newton_hydro.py $OUT "$@" 2>&1 | grep -E "^newton_hydro|Error:" | head -1 | cut -c1-200; }
STAGE=${1:-1}
if [ $STAGE = 1 ]; then for P in C F; do for R in 16 32 64 128; do for S in 1 4; do g --pad=$P --worlds=64 --res=$R --band=2 --reduce=1 --sub=$S --kh=1e9; done; done; done; fi
if [ $STAGE = 2 ]; then for P in C F; do for X in "--moment=1" "--anchor=1" "--moment=1 --anchor=1" "--reduce=0"; do g --pad=$P --worlds=64 --res=${2:-32} --band=2 --reduce=1 --sub=${3:-1} --kh=1e9 $X; done; done; fi
