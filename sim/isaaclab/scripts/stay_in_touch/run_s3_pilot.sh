#!/usr/bin/env bash
# SiT Study 3, exploratory pilot (cycle 1, 2026-12-11): the finger walk on V1E's base with Study 2's faces, one seed,
# one 200-iteration segment per condition (4096 envs, the walk's unchanged reward, observations and PPO), then the walk
# evaluation (1024 envs, eval seeds 94000/95000, pad mu 1.3) and the penetration audit (64 envs). Conditions are
# "HAND:MULTICCD". After each: contact usage (contact_usage.py, 64 envs) and the audit check (4 mm pads).
# Usage: scripts/stay_in_touch/run_s3_pilot.sh "V1EC:0 V1EC:1 V1EFR:1 V1W:1" [seed] [iterations] [num_envs]
cd "$(dirname "$0")/../.."
CONDS=${1:-"V1EC:0 V1EC:1 V1EFR:1 V1W:1"}; SD=${2:-20}; IT=${3:-200}; NE=${4:-4096}
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
EXP=stay_in_touch_s3pilot; R=logs/stay_in_touch/s3_pilot; mkdir -p $R; LOG=$R/driver.log
log() { echo "$(date '+%F %T') $*" >> $LOG; }
run() { local name=$1; shift; log "START $name: $*"; local t=$(date +%s); "$@" > $R/$name.out 2>&1; local rc=$?; log "EXIT $name rc=$rc wall_s=$(( $(date +%s) - t ))"; return $rc; }
for C in $CONDS; do
  H=${C%%:*}; M=${C##*:}; TAG=${H}m${M}s${SD}; [ $NE = 4096 ] || TAG=${TAG}n$NE
  export CODE_MULTICCD=$M
  RUN=$(ls -td logs/rsl_rl/$EXP/*_${TAG}_seg1 2>/dev/null | head -1)
  [ -n "$RUN" ] && ls $RUN/model_*.pt >/dev/null 2>&1 || { run train_$TAG uv run python scripts/rotate_cube/train.py --task CoDe-Finger-Walk-$H \
      --experiment $EXP --iterations $IT --num_envs $NE --seed $SD --no_video --label ${TAG}_seg1 --logger tensorboard; RUN=$(ls -td logs/rsl_rl/$EXP/*_${TAG}_seg1 | head -1); }
  CKPT=$PWD/$RUN/model_$(ls $RUN | sed -n "s/^model_\([0-9]*\)\.pt$/\1/p" | sort -n | tail -1).pt
  for S in 94000 95000; do
    OUT=$R/eval_${TAG}_seed$S.json
    [ -f $OUT ] || CODE_CONTACT_PAD_MU=1.3 run eval_${TAG}_$S uv run --extra rsl-rl python scripts/finger_relay/eval_walk.py \
      --task CoDe-Finger-Walk-$H-Eval --checkpoint $CKPT --num_envs 1024 --eval_seed $S --output $OUT physics=newton_mjwarp
  done
  [ -f $R/audit_${TAG}.npz ] || run audit_$TAG uv run --extra rsl-rl python scripts/stay_in_touch/audit_walk.py --task CoDe-Finger-Walk-$H-Eval \
    --checkpoint $CKPT --num_envs 64 --output $R/audit_${TAG}.npz physics=newton_mjwarp
  [ -f $R/usage_${TAG}.json ] || run usage_$TAG uv run --extra rsl-rl python scripts/stay_in_touch/contact_usage.py --task CoDe-Finger-Walk-$H-Eval \
    --checkpoint $CKPT --num_envs 64 --output $R/usage_${TAG}.json physics=newton_mjwarp
  [ -f $R/audit_${TAG}_check.npz ] || run check_$TAG uv run python scripts/stay_in_touch/audit_check.py $R/audit_${TAG}.npz --pad_thick_mm 4
  log "DONE $TAG checkpoint=$CKPT"
done
log ALLDONE
