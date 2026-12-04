#!/usr/bin/env bash
# Train an ARISTO Jenga task (W&B project aristo-jenga, group aristo_jenga) with a 5 s clip every ~100 iterations,
# uploaded by video_uploader.py to a companion run as they appear.
#   scripts/aristo/train.sh <Pull|Insert> <run_name> [iterations] [extra isaaclab train args...]
set -euo pipefail
cd "$(dirname "$0")/../.."
MODE=$1; NAME=$2; ITERS=${3:-600}; shift 3 || shift $#
EXP=aristo_jenga_$(echo "$MODE" | tr '[:upper:]' '[:lower:]')
ID=$(python3 -c "import secrets,string;print(''.join(secrets.choice(string.ascii_lowercase+string.digits) for _ in range(8)))")
mkdir -p logs/aristo
env -u DISPLAY -u WAYLAND_DISPLAY PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 WANDB_RUN_GROUP=aristo_jenga WANDB_RUN_ID=$ID \
  nice -n 19 uv run --extra rsl-rl --extra video --extra wandb isaaclab train --rl_library rsl_rl \
  --task "CoDe-Aristo-Jenga-$MODE" --num_envs 1024 --seed 1 --max_iterations "$ITERS" --run_name "$NAME" \
  --logger wandb --log_project_name aristo-jenga --video --video_length 150 --video_interval 3200 --viz newton_gl \
  "$@" > "logs/aristo/train_$NAME.log" 2>&1 &
TRAIN=$!
for _ in $(seq 1 120); do
  RUN=$(ls -d logs/rsl_rl/$EXP/*_"$NAME" 2>/dev/null | tail -1 || true)
  [ -n "$RUN" ] && break; sleep 5
done
LAST=$((ITERS - 1))
nice -n 19 uv run --extra wandb python scripts/aristo/video_uploader.py --run_dir "$RUN" --until "$RUN/model_$LAST.pt" \
  > "logs/aristo/uploader_$NAME.log" 2>&1 &
echo "train pid $TRAIN, run $RUN"
