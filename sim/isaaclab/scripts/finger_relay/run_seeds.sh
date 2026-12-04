#!/usr/bin/env bash
# More training seeds of the 7b' walk and the 7a' relay (docs/experimental/pr_mr.md, "Pre-registration: training seeds
# 22-24"), the seed-21 drivers' lineage (logs/finger_{walk,relay}/run/driver_s21.sh) with only the seed changed: O in
# 200-iteration segments, an O eval after each (1024 envs, eval seeds 94000/95000, mu 1.3), stop when the gain is below
# 5 % or after 5 segments; the release is the stopped segment's last checkpoint. Gates: the driver's own (walk >= 50 mm,
# relay >= 180 deg) and the pre-registered validity gate (half of seed 20's O: walk >= 260 mm, relay >= 140 deg). Then
# the Isaac Lab transfer (run_mr_transfer.sh) and, on the CPU in the background (nice), the Drake transfer.
# Usage: scripts/finger_relay/run_seeds.sh walk|relay "22 23 24"   (skips segments and outputs that exist)
cd "$(dirname "$0")/../.."
K=$1; SEEDS=${2:-22 23 24}
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
if [ "$K" = walk ]; then
  TASK=CoDe-Finger-Walk-O; EXP=code_finger_walk; EVAL=eval_walk.py; KEY=walked_mm_mean; GATE0=50; GATE=260
  DRAKE=(--match mujoco); DTAG=wm1; CKVAR=WALK_CKPTS
else
  TASK=CoDe-Finger-Relay-O; EXP=code_finger_relay; EVAL=eval_relay.py; KEY=rotation_deg_mean; GATE0=180; GATE=140
  DRAKE=(); DTAG=pt1; CKVAR=RELAY_CKPTS
fi
R=logs/finger_$K/run; mkdir -p $R
LOG=$R/driver_seeds.log
log() { echo "$(date '+%F %T') $*" >> $LOG; }
run() { local name=$1; shift; log "START $name: $*"; "$@" > $R/$name.out 2>&1; local rc=$?; log "EXIT $name rc=$rc"; return $rc; }
mean() { python3 -c "import json,sys; print(sum(json.load(open(f))['$KEY'] for f in sys.argv[1:])/len(sys.argv[1:]))" "$@"; }
for SD in $SEEDS; do
  CKPT="" PREV=0
  for SEG in 1 2 3 4 5; do
    ARGS=(--task $TASK --experiment $EXP --iterations 200 --num_envs 4096 --seed $SD --no_video --label ${K}s${SD}_seg$SEG
          --wandb_group pip_only)
    [ -n "$CKPT" ] && ARGS+=(--checkpoint $CKPT)
    RUN=$(ls -td logs/rsl_rl/$EXP/*_${K}s${SD}_seg$SEG 2>/dev/null | head -1)
    [ -n "$RUN" ] && ls $RUN/model_*.pt >/dev/null 2>&1 || { run train_s${SD}_seg$SEG uv run python scripts/rotate_cube/train.py "${ARGS[@]}" || log "seg $SEG nonzero exit"; RUN=$(ls -td logs/rsl_rl/$EXP/*_${K}s${SD}_seg$SEG | head -1); }
    CKPT=$PWD/$RUN/model_$(ls $RUN | sed -n "s/^model_\([0-9]*\)\.pt$/\1/p" | sort -n | tail -1).pt
    for S in 94000 95000; do
      OUT=$R/checks${SD}_seg${SEG}_seed$S.json
      [ -f $OUT ] || CODE_CONTACT_PAD_MU=1.3 run $(basename $OUT .json) uv run --extra rsl-rl python scripts/finger_relay/$EVAL \
        --task ${TASK}-Eval --checkpoint $CKPT --num_envs 1024 --eval_seed $S --output $OUT physics=newton_mjwarp
    done
    V=$(mean $R/checks${SD}_seg${SEG}_seed94000.json $R/checks${SD}_seg${SEG}_seed95000.json)
    log "SEGMENT s$SD $SEG checkpoint=$CKPT O $KEY $V (previous $PREV)"
    if python3 -c "import sys; p=$PREV; r=$V; sys.exit(0 if p > 0 and (r - p) < 0.05 * abs(p) else 1)"; then
      log "PLATEAU s$SD at segment $SEG"; break; fi
    PREV=$V
  done
  if ! python3 -c "import sys; sys.exit(0 if $V >= $GATE0 and $V >= $GATE else 1)"; then
    log "GATE_FAIL s$SD O $V (driver gate $GATE0, validity gate $GATE)"; continue; fi
  log "GATE_PASS s$SD O $V; release $CKPT"
  T=logs/pr_mr_transfer_s$SD; mkdir -p $T/$K
  PRE=$([ $K = relay ] && echo face_)
  for S in 94000 95000; do [ -f $T/$K/${PRE}O_mu1.3_seed$S.json ] || cp $R/checks${SD}_seg${SEG}_seed$S.json $T/$K/${PRE}O_mu1.3_seed$S.json; done
  env TRANSFER_DIR=$T $CKVAR=$CKPT HANDS="O MRM SK U R" PARTS=$K bash scripts/rotate_cube/run_mr_transfer.sh
  log "ISAAC_DONE s$SD"
  ( uv run python ../drake/policy_transfer.py export --only $K $SD --checkpoint ${CKPT#$PWD/logs/rsl_rl/} > $R/drake_export_s$SD.out 2>&1
    cd ../drake
    for CT in hydro point; do
      nice -n 10 uv run python policy_transfer.py run --task $K ${DRAKE[@]} --hands O MRM SK U R --seeds $SD --episodes 32 \
        --workers 4 --tag ${DTAG}_$CT --contact $CT > ../isaaclab/$R/drake_s${SD}_$CT.out 2>&1
    done
    echo "$(date '+%F %T') DRAKE_DONE s$SD" >> ../isaaclab/$LOG ) &
done
wait
log "SEEDS_DONE $K"
