#!/usr/bin/env bash
# SiT Study 3: peak GPU memory of a 5-iteration walk training per hand, multi-CCD setting and env count (nvidia-smi
# every 1 s). Usage: scripts/stay_in_touch/run_s3_memory.sh "V1EC V1W" "0 1" "2048 3072"
cd "$(dirname "$0")/../.."
R=logs/stay_in_touch/s3_pilot/mem; mkdir -p $R
for H in ${1:-V1EC V1W}; do for M in ${2:-0 1}; do for N in ${3:-2048 3072}; do
  ( while true; do nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits; sleep 1; done ) > $R/mem_${H}_m${M}_n$N.txt & SP=$!
  CODE_MULTICCD=$M PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 900 uv run python scripts/rotate_cube/train.py --task CoDe-Finger-Walk-$H \
    --experiment stay_in_touch_s3mem --iterations 5 --num_envs $N --seed 20 --no_video --label mem_${H}m${M}n$N --logger tensorboard > $R/train_${H}_m${M}_n$N.out 2>&1
  kill $SP; echo "$H mccd$M n$N peak $(sort -n $R/mem_${H}_m${M}_n$N.txt | tail -1) MiB $(grep -o '"status": "[a-z]*"' $R/train_${H}_m${M}_n$N.out)"
done; done; done
