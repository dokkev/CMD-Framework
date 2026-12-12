#!/usr/bin/env bash
# SiT Study 5: counterfactual evaluation of trained walk policies under changed contact settings (no retraining):
# solref time constant 8 / 12 (training) / 20 ms; walk evaluation 1024 envs (eval seed 94000, pad mu 1.3).
cd "$(dirname "$0")/../.."
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
R=logs/stay_in_touch/s5; mkdir -p $R
for HT in "V1EC:V1ECm0s20n2048" "V1S6:V1S6m0s20"; do H=${HT%%:*}; TAG=${HT##*:}
  RUN=$(ls -td logs/rsl_rl/stay_in_touch_s3pilot/*_${TAG}_seg1 | head -1); CK=$PWD/$RUN/model_$(ls $RUN | sed -n "s/^model_\([0-9]*\)\.pt$/\1/p" | sort -n | tail -1).pt
  for TC in 0.008 0.012 0.020; do OUT=$R/eval_${TAG}_tc$TC.json
    [ -f $OUT ] || CODE_CONTACT_SOLREF=$TC CODE_CONTACT_PAD_MU=1.3 uv run --extra rsl-rl python scripts/finger_relay/eval_walk.py --task CoDe-Finger-Walk-$H-Eval \
      --checkpoint $CK --num_envs 1024 --eval_seed 94000 --output $OUT physics=newton_mjwarp > $R/eval_${TAG}_tc$TC.out 2>&1
    echo "$TAG tc $TC: $(python3 -c "import json;d=json.load(open('$OUT'));print(round(d['walked_mm_mean']), round(d['dropped_rate'],3))" 2>/dev/null)"
  done; done
