#!/usr/bin/env bash
# G1 supplement: S6 and W did not fit 1024 worlds (per-feature SDFs); their tilt wrench from 13 worlds and cost at 64 / 256.
cd "$(dirname "$0")/.."
OUT=../report/SiT/data/study2_expG1_newton_hydro.json
for N in 13 64 256; do for P in bump_s6 W; do
  for S in "64 6 1 4 1e9" "32 1 1 1 1e9" "64 6 0 4 1e9" "64 6 1 1 1e9" "64 6 1 4 3e9"; do set -- $S
    timeout 1500 nice uv run python study2/expG_newton_hydro.py $OUT --pad=$P --worlds=$N --res=$1 --band=$2 --reduce=$3 --sub=$4 --kh=$5 2>&1 \
      | grep -E "^newton_hydro|Error:" | head -2 || true
  done; done; done
for P in F C; do for S in "64 6 1 4 1e9" "32 1 1 1 1e9"; do set -- $S   # matched small-batch rows for F and C
  timeout 1500 nice uv run python study2/expG_newton_hydro.py $OUT --pad=$P --worlds=256 --res=$1 --band=$2 --reduce=$3 --sub=$4 --kh=$5 2>&1 | grep -E "^newton_hydro|Error:" | head -2 || true
done; done
