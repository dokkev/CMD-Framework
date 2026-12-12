#!/usr/bin/env bash
# SiT Study 3, cheap screening before any more training (user, 2026-12-11): the same motion on every face.
# A) the trained C-face walk policy (V1EC, multi-CCD off, 4,096 envs, 200 it) run zero-shot on V1EC / V1EFR / V1W,
#    multi-CCD off and on: walk evaluation (1,024 envs, seed 94000), contact usage (64), penetration audit (64).
# B) the scripted walk controller (no learning) on the same hands and settings: contact usage and audit (64).
cd "$(dirname "$0")/../.."
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
R=logs/stay_in_touch/s3_cheap; mkdir -p $R; LOG=$R/driver.log
CK=${1:-$PWD/logs/rsl_rl/stay_in_touch_s3pilot/2026-12-11_17-50-32_finger_walk_V1EC_s20_V1ECm0s20_seg1/model_199.pt}
log() { echo "$(date '+%F %T') $*" >> $LOG; }
run() { local name=$1; shift; [ -f $R/$name.done ] && return; log "START $name"; local t=$(date +%s); "$@" > $R/$name.out 2>&1; local rc=$?; log "EXIT $name rc=$rc wall_s=$(( $(date +%s) - t ))"; [ $rc = 0 ] && touch $R/$name.done; }
log "policy $CK"
for H in V1EC V1EFR V1W; do for M in 0 1; do
  export CODE_MULTICCD=$M; T=${H}m$M
  run evalP_$T env CODE_CONTACT_PAD_MU=1.3 uv run --extra rsl-rl python scripts/finger_relay/eval_walk.py --task CoDe-Finger-Walk-$H-Eval --checkpoint $CK --num_envs 1024 --eval_seed 94000 --output $R/evalP_$T.json physics=newton_mjwarp
  run usageP_$T uv run --extra rsl-rl python scripts/stay_in_touch/contact_usage.py --task CoDe-Finger-Walk-$H-Eval --checkpoint $CK --num_envs 64 --output $R/usageP_$T.json physics=newton_mjwarp
  run auditP_$T uv run --extra rsl-rl python scripts/stay_in_touch/audit_walk.py --task CoDe-Finger-Walk-$H-Eval --checkpoint $CK --num_envs 64 --output $R/auditP_$T.npz physics=newton_mjwarp
  run checkP_$T uv run python scripts/stay_in_touch/audit_check.py $R/auditP_$T.npz --pad_thick_mm 4
  run usageS_$T uv run --extra rsl-rl python scripts/stay_in_touch/contact_usage.py --task CoDe-Finger-Walk-$H-Eval --scripted --num_envs 64 --output $R/usageS_$T.json physics=newton_mjwarp
  run auditS_$T uv run --extra rsl-rl python scripts/stay_in_touch/audit_walk.py --task CoDe-Finger-Walk-$H-Eval --scripted --num_envs 64 --output $R/auditS_$T.npz physics=newton_mjwarp
  run checkS_$T uv run python scripts/stay_in_touch/audit_check.py $R/auditS_$T.npz --pad_thick_mm 4
done; done
log ALLDONE
