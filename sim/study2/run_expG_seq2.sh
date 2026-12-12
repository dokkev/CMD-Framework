#!/usr/bin/env bash
# G stage 2-3 (GPU): contact-reduction variants for C and F at 64 worlds (SDF 32, band 2 mm, 1 and 4 substeps), then
# buffer fraction and batch scaling (1..1024) for the base and the best reduction variant. Variant flags come first
# (expG_newton_hydro's arg() takes the first match).
cd "$(dirname "$0")/.."
OUT=../report/SiT/data/study2_expG_seq.json
g() { timeout 1500 nice uv run python study2/expG_newton_hydro.py $OUT "$@" 2>&1 | grep -E "^newton_hydro|Error:" | head -1 | cut -c1-200; }
for P in C F; do for S in 1 4; do
  for X in "--moment=1" "--anchor=1" "--reduce=0"; do g $X --pad=$P --worlds=64 --res=32 --band=2 --reduce=1 --sub=$S --kh=1e9; done; done; done
for P in C F; do for X in "" "--moment=1"; do for N in 1 4 16 256 1024; do
  g $X --pad=$P --worlds=$N --res=32 --band=2 --reduce=1 --sub=1 --kh=1e9; done; done
  for B in 0.25 0.5; do g --buffer=$B --pad=$P --worlds=1024 --res=32 --band=2 --reduce=1 --sub=1 --kh=1e9; done; done
