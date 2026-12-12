#!/usr/bin/env bash
# SiT Study 2 Experiment D: the bump_s6 hand (V1S6) in the training pipeline, no training. Runtime model and buffers,
# training memory at 2,048 / 4,096 envs (5 iterations), and rollouts of the existing C-face walk policy (S3-1) for walk
# evaluation, contact usage and the penetration audit; V1EC and V1W as the comparison where not measured before.
cd "$(dirname "$0")/../.."
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
R=logs/stay_in_touch/expD; LOG=$R/driver.log
CK=$PWD/logs/rsl_rl/stay_in_touch_s3pilot/2026-12-11_17-50-32_finger_walk_V1EC_s20_V1ECm0s20_seg1/model_199.pt
log() { echo "$(date '+%F %T') $*" >> $LOG; }
run() { local n=$1; shift; [ -f $R/$n.done ] && return; log "START $n"; local t=$(date +%s); "$@" > $R/$n.out 2>&1; local rc=$?; log "EXIT $n rc=$rc wall_s=$(( $(date +%s)-t ))"; [ $rc = 0 ] && touch $R/$n.done; }
export CODE_MULTICCD=0
run dump uv run python scripts/stay_in_touch/dump_mjw_model.py --task CoDe-Finger-Walk-V1S6-Eval --num_envs 2 --output $R/mjw_model_V1S6.json physics=newton_mjwarp
run buffer uv run python scripts/stay_in_touch/hand_buffer.py --task CoDe-Finger-Walk-V1S6-Eval --num_envs 64 --output $R/hand_buffer_V1S6.json physics=newton_mjwarp
run memory bash scripts/stay_in_touch/run_s3_memory.sh "V1S6" "0" "2048 4096"
run eval uv run --extra rsl-rl python scripts/finger_relay/eval_walk.py --task CoDe-Finger-Walk-V1S6-Eval --checkpoint $CK --num_envs 1024 --eval_seed 94000 --output $R/eval_V1S6.json physics=newton_mjwarp
run usage uv run --extra rsl-rl python scripts/stay_in_touch/contact_usage.py --task CoDe-Finger-Walk-V1S6-Eval --checkpoint $CK --num_envs 64 --output $R/usage_V1S6.json physics=newton_mjwarp
run usageS uv run --extra rsl-rl python scripts/stay_in_touch/contact_usage.py --task CoDe-Finger-Walk-V1S6-Eval --scripted --num_envs 64 --output $R/usageS_V1S6.json physics=newton_mjwarp
run audit uv run --extra rsl-rl python scripts/stay_in_touch/audit_walk.py --task CoDe-Finger-Walk-V1S6-Eval --checkpoint $CK --num_envs 64 --output $R/audit_V1S6.npz physics=newton_mjwarp
run check uv run python scripts/stay_in_touch/audit_check.py $R/audit_V1S6.npz --pad_thick_mm 4
log ALLDONE
