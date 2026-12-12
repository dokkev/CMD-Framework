#!/usr/bin/env bash
# SiT Study 2 Experiment G1: Newton 1.9 hydroelastic, limited sweep of the settings it exposes (GPU), one process each.
# World w holds tilt w mod 13 (the block, 5 N); the first 13 worlds give the tilt wrench (compared with the FEA later),
# all worlds give the cost. Sparse: base, cheap, fine SDF, no contact reduction, 1 substep, stiffer kh.
cd "$(dirname "$0")/.."
OUT=../report/SiT/data/study2_expG1_newton_hydro.json
for N in 1024 4096; do for P in F C bump_s6 W; do
  for S in "64 6 1 4 1e9" "32 1 1 1 1e9" "128 6 1 4 1e9" "64 6 0 4 1e9" "64 6 1 1 1e9" "64 6 1 4 3e9"; do set -- $S
    timeout 1500 nice uv run python study2/expG_newton_hydro.py $OUT --pad=$P --worlds=$N --res=$1 --band=$2 --reduce=$3 --sub=$4 --kh=$5 2>&1 \
      | grep -E "^newton_hydro|Error|out of memory" | head -2 || true
    [ ${PIPESTATUS[0]} -ne 0 ] && echo "FAILED $P n$N $S"
  done; done; done
