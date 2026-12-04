#!/usr/bin/env bash
# More training seeds of the cube release lineage (docs/experimental/pr_mr.md, "Pre-registration: training seeds 22-24"),
# one training at a time: v2 seg1 (500 it) -> v2c seg1 from its model_499, seg2 (goal bonus 5, entropy 0.001, std cap
# 1.0, 500 it each); the release is the last checkpoint. Then O's held-out eval (the validity gate: mean signed rotation
# at mu 1.3 >= 460 deg, half of seed 20's 919), the redesigns' Isaac Lab eval (run_mr_transfer.sh), and, on the CPU in
# the background (nice), the Drake transfer (sim/drake/policy_transfer.py, point and hydroelastic).
# Usage: SEEDS="22 23 24" scripts/rotate_cube/run_cube_seeds.sh   (skips segments and outputs that exist)
cd "$(dirname "$0")/../.."
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
E=logs/rsl_rl/code_rotate_cube_omnireset_v2
L=logs/rotate_cube/omnireset_v2c_seeds_run; mkdir -p $L
log() { echo "$(date '+%F %T') $*" | tee -a $L/driver.log; }
OVR="--override agent.algorithm.entropy_coef=0.001 --override agent.actor.distribution_cfg.std_range=[0.001,1.0]"
last() { ls -d $E/*_$1 2>/dev/null | tail -1; }
train() {  # $1 seed, $2 segment label, $3 checkpoint or "", then env assignments via the caller
  local S=$1 SEG=$2 C=$3 EXTRA=()
  [ -n "$C" ] && EXTRA=(--checkpoint $C $OVR)
  log "START s$S $SEG ${C:+from $C}"
  uv run python scripts/rotate_cube/train.py --task CoDe-Rotate-Cube-O-OmniResetV2 --experiment code_rotate_cube_omnireset_v2 \
    --iterations 500 --num_envs 4096 --seed $S --no_video --label s${S}_$SEG ${EXTRA[@]} > $L/train_s${S}_$SEG.out 2>&1
  log "EXIT s$S $SEG rc=$?"
}
for S in ${SEEDS:-22 23 24}; do
  [ -f $(last s${S}_v2_seg1)/model_499.pt ] || train $S v2_seg1 ""
  C=$(last s${S}_v2_seg1)/model_499.pt; [ -f $C ] || { log "missing $C"; continue; }
  [ -f $(last s${S}_v2c_seg1)/model_998.pt ] || CODE_OMNIRESET_GOAL_BONUS=5 train $S v2c_seg1 $PWD/$C
  C=$(ls $(last s${S}_v2c_seg1)/model_*.pt | sort -V | tail -1)
  [ -f $(last s${S}_v2c_seg2)/model_1497.pt ] || CODE_OMNIRESET_GOAL_BONUS=5 train $S v2c_seg2 $PWD/$C
  REL=$(ls $(last s${S}_v2c_seg2)/model_*.pt | sort -V | tail -1); log "RELEASE s$S $REL"
  T=logs/pr_mr_transfer_s$S
  TRANSFER_DIR=$T CUBE_CKPT=$PWD/$REL HANDS="O" PARTS="cube" bash scripts/rotate_cube/run_mr_transfer.sh
  O=$(python3 -c "import json; print(sum(json.load(open(f'$T/cube/eval_O_mu1.3_seed{s}.json'))['signed_rotation_deg_mean'] for s in (94000, 95000)) / 2)")
  if python3 -c "import sys; sys.exit(0 if $O >= 460 else 1)"; then log "GATE_PASS s$S O $O deg"; else log "GATE_FAIL s$S O $O deg < 460"; continue; fi
  TRANSFER_DIR=$T CUBE_CKPT=$PWD/$REL HANDS="MRM SK U R" PARTS="cube" bash scripts/rotate_cube/run_mr_transfer.sh
  log "ISAAC_DONE s$S"
  ( uv run python ../drake/policy_transfer.py export --only cube $S --checkpoint ${REL#logs/rsl_rl/} > $L/drake_export_s$S.out 2>&1
    cd ../drake
    for CT in point hydro; do
      nice -n 10 uv run python policy_transfer.py run --task cube --hands O MRM SK U R --seeds $S --episodes 32 --workers 4 \
        --tag pt1_$CT --contact $CT > ../isaaclab/$L/drake_s${S}_$CT.out 2>&1
    done
    echo "$(date '+%F %T') DRAKE_DONE s$S" >> ../isaaclab/$L/driver.log ) &
done
wait
log "CUBE_SEEDS_DONE"
