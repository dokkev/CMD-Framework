#!/usr/bin/env bash
# SiT Study 3 pilot: contact-usage analysis (contact_usage.py, 64 envs, eval seed 94000) of each pilot checkpoint,
# under the multi-CCD setting it was trained with. Usage: scripts/stay_in_touch/run_s3_usage.sh "V1EC:0 V1EC:1 ..." [seed]
cd "$(dirname "$0")/../.."
CONDS=${1:-"V1EC:0 V1EC:1 V1EFR:1 V1W:1"}; SD=${2:-20}
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
R=logs/stay_in_touch/s3_pilot; LOG=$R/driver.log
for C in $CONDS; do
  H=${C%%:*}; M=${C##*:}; TAG=${H}m${M}s${SD}
  RUN=$(ls -td logs/rsl_rl/stay_in_touch_s3pilot/*_${TAG}_seg1 2>/dev/null | head -1); [ -n "$RUN" ] || continue
  CKPT=$PWD/$RUN/model_$(ls $RUN | sed -n "s/^model_\([0-9]*\)\.pt$/\1/p" | sort -n | tail -1).pt
  [ -f $R/usage_$TAG.json ] && continue
  echo "$(date '+%F %T') START usage_$TAG $CKPT" >> $LOG
  CODE_MULTICCD=$M uv run --extra rsl-rl python scripts/stay_in_touch/contact_usage.py --task CoDe-Finger-Walk-$H-Eval \
    --checkpoint $CKPT --num_envs 64 --output $R/usage_$TAG.json physics=newton_mjwarp > $R/usage_$TAG.out 2>&1
  echo "$(date '+%F %T') EXIT usage_$TAG rc=$?" >> $LOG
done
