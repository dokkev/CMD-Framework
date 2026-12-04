#!/bin/bash
# Random redesign check (docs/experimental/random_redesign_check.md): experiments 21 and 23 for the 24 randomly drawn
# 7 mm redesigns rnd1_00..rnd1_23, point contact, then hydroelastic, with the existing scripts' arguments.
# usage: nice -n 10 ./run_rnd1.sh [point|hydro23|hydro21|all]
# (hydro21 is about 280 s per file here, ~7 h for the 22 hands on 8 workers; not run for the first report)
cd "$(dirname "$0")"
T=${TAG:-rnd1}  # TAG=rnd2 ./run_rnd1.sh point
H=$(for i in $(seq -w 0 23); do f=../../design/output/sim/study3/hands/cfl_q120_h3to7_${T}_$i.yaml; [ -f "$f" ] && printf "${T}_%s " "$i"; done)  # hands the CoDe model could represent
what=${1:-all}
if [ "$what" = point ] || [ "$what" = all ]; then
  ./run_batch.sh point e21 $H
  ./run_pullin.sh point e23 8 $H
fi
if [ "$what" = hydro23 ] || [ "$what" = all ]; then
  W=8 ./run_hydro.sh 23 e23h - $H
fi
if [ "$what" = hydro21 ] || [ "$what" = all ]; then
  ./run_batch.sh hydro e21 $H
fi
