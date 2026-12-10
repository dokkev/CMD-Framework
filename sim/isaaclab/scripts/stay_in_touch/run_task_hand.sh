#!/usr/bin/env bash
# Stay in Touch: the finger walk on hand OC (O with the continuous joint cover), trained like O's seed lineage
# (scripts/finger_relay/run_seeds.sh walk): 200-iteration segments, an OC eval after each (1024 envs, eval seeds
# 94000/95000, pad mu 1.3), stop when the gain is below 5 % or after 5 segments; then the penetration audit
# (audit_walk.py) of the released checkpoint. Usage: scripts/stay_in_touch/run_walk_hand.sh "20" [OC|OB]
cd "$(dirname "$0")/../.."
SEEDS=${1:-20}; HAND=${2:-OC}; PREFIX=${3:-CoDe-Finger-Walk}
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
TASK=$PREFIX-$HAND; EXP=stay_in_touch_walk; KEY=walked_mm_mean
TAG=$(echo $PREFIX | sed "s/CoDe-Finger-//" | tr A-Z a-z); R=logs/stay_in_touch/${TAG}_$HAND; mkdir -p $R
LOG=$R/driver.log
log() { echo "$(date '+%F %T') $*" >> $LOG; }
run() { local name=$1; shift; log "START $name: $*"; "$@" > $R/$name.out 2>&1; local rc=$?; log "EXIT $name rc=$rc"; return $rc; }
mean() { python3 -c "import json,sys; print(sum(json.load(open(f))['$KEY'] for f in sys.argv[1:])/len(sys.argv[1:]))" "$@"; }
for SD in $SEEDS; do
  CKPT="" PREV=0
  for SEG in 1 2 3 4 5; do
    ARGS=(--task $TASK --experiment $EXP --iterations 200 --num_envs 4096 --seed $SD --no_video --label ${TAG}${HAND}s${SD}_seg$SEG
          --wandb_group stay_in_touch)
    [ -n "$CKPT" ] && ARGS+=(--checkpoint $CKPT)
    RUN=$(ls -td logs/rsl_rl/$EXP/*_${TAG}${HAND}s${SD}_seg$SEG 2>/dev/null | head -1)
    [ -n "$RUN" ] && ls $RUN/model_*.pt >/dev/null 2>&1 || { run train_s${SD}_seg$SEG uv run python scripts/rotate_cube/train.py "${ARGS[@]}" || log "seg $SEG nonzero exit"; RUN=$(ls -td logs/rsl_rl/$EXP/*_${TAG}${HAND}s${SD}_seg$SEG | head -1); }
    CKPT=$PWD/$RUN/model_$(ls $RUN | sed -n "s/^model_\([0-9]*\)\.pt$/\1/p" | sort -n | tail -1).pt
    for S in 94000 95000; do
      OUT=$R/checks${SD}_seg${SEG}_seed$S.json
      [ -f $OUT ] || CODE_CONTACT_PAD_MU=1.3 run $(basename $OUT .json) uv run --extra rsl-rl python scripts/finger_relay/eval_walk.py \
        --task ${TASK}-Eval --checkpoint $CKPT --num_envs 1024 --eval_seed $S --output $OUT physics=newton_mjwarp
    done
    V=$(mean $R/checks${SD}_seg${SEG}_seed94000.json $R/checks${SD}_seg${SEG}_seed95000.json)
    log "SEGMENT s$SD $SEG checkpoint=$CKPT $HAND $KEY $V (previous $PREV)"
    if python3 -c "import sys; p=$PREV; r=$V; sys.exit(0 if p > 0 and (r - p) < 0.05 * abs(p) else 1)"; then
      log "PLATEAU s$SD at segment $SEG"; break; fi
    PREV=$V
  done
  log "RELEASE s$SD $CKPT"
  run audit_s$SD uv run --extra rsl-rl python scripts/stay_in_touch/audit_walk.py --task ${TASK}-Eval --checkpoint $CKPT \
    --num_envs 64 --output $R/audit_${TAG}_${HAND}_s$SD.npz physics=newton_mjwarp
done
log DONE
