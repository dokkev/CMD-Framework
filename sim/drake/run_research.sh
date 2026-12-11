#!/bin/bash
# Study 3's Drake tasks on the research joint design's hands, against the research O (STUDY3_O): 23 acquisition,
# 29z fingertip disk (64 draws, seed 29), 35 box pivot (64 draws, seed 35), 38 hook; each with O's noise-floor run.
# Hands and placements: design/scripts/research/hardware/study3_hands.py. Pull-out (21) is run separately (tag res).
# usage: run_research.sh <workers> [tasks...]   (tasks: pullin tipdial pivot hook; default all)
cd "$(dirname "$0")"
export STUDY3_O=h3to3_reso HOOK_PLACES=hook_places_res.json
W=$1; shift
TASKS=${@:-pullin tipdial pivot hook}
G=../../design/output/research/hardware/study3/grasps.json
HANDS="O h3to5_rescode h3to7_rescode h3to9_rescode h3to5_resskel h3to7_resskel h3to9_resskel"
for task in $TASKS; do case $task in
pullin)
  for hand in $HANDS O@n; do h=${hand%@n}; extra=(); tag=res23; [ "$hand" = O@n ] && { extra=(--delta_deg 5.05); tag=res23n; }
    for a in 3 6; do for mu in 1.3 2.0; do for r in 15 20; do
      nice -n 19 uv run python two_pad_drake.py --task pullin --offset_mm $a --tip_load_n 1.5 --face_load_n 1.5 \
        --spin_damping 2.0 --hand $h --mu $mu --radius_mm $r --contact point --grasps $G --tag "$tag-a$a" \
        --workers $W "${extra[@]}" 2>&1 | grep -E "Error|Gate 0"
    done; done; done; done ;;
tipdial)
  nice -n 19 uv run python dial_placements.py --tip z --random 64 --seed 29 --out logs/tipdial_z_res29.json | tail -1
  for hand in $HANDS O@n; do h=${hand%@n}; extra=(); tag=res29z; [ "$hand" = O@n ] && { extra=(--delta_deg 0.05); tag=res29zn; }
    for mu in 1.3 2.0; do
      nice -n 19 uv run python two_pad_drake.py --task tipdial --tip_mode z --hand $h --mu $mu --any_radius \
        --grasps logs/tipdial_z_res29.json --delta_deg 0 --dial_k 60 --tip_dr 1e-4 --approach_s 1 --sweep_s 3 \
        --hold_s 1 --sweep_deg 40 --contact point --tag $tag --workers $W "${extra[@]}" 2>&1 | grep -E "Error|Gate 0"
    done; done ;;
pivot)
  nice -n 19 uv run python box_pivot.py draws --n 64 --seed 35 --out logs/pivot_res35.json | tail -1
  nice -n 19 uv run python box_pivot.py run --hands $HANDS --draws logs/pivot_res35.json --tag res35 --workers $W
  nice -n 19 uv run python box_pivot.py run --hands O --draws logs/pivot_res35.json --tag res35n --delta_deg 0.05 --workers $W ;;
hook)
  nice -n 19 uv run python hook_pull.py place --radii 5 6 7 8 --q_lo 80 | tail -1
  nice -n 19 uv run python hook_pull.py run --hands $HANDS --tag res38 --workers $W
  nice -n 19 uv run python hook_pull.py run --hands O --tag res38n --delta_deg 5.05 --workers $W ;;
esac; echo "== $task done $(date +%H:%M)"; done
