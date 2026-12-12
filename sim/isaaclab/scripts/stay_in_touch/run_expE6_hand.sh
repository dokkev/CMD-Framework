#!/usr/bin/env bash
# SiT Study 2 Experiment E6: full-hand cost per configuration (hand_cost.py: scripted walk, 100 warm-up + 300 timed control
# steps, env-steps/s, nacon per env, process GPU memory), one process per case, at a common batch and at 4096.
# V1S6 uses the default 2 mm sphere-pad gap (D2) and default buffers; V1W its own enlarged buffers (env_cfg).
cd "$(dirname "$0")/../.."
R=logs/stay_in_touch/expE6; mkdir -p $R
for N in ${1:-2048 4096}; do for HM in ${2:-V1EC:0 V1EC:1 V1EFR:1 V1W:0 V1S6:0}; do H=${HM%:*}; M=${HM#*:}
  CODE_MULTICCD=$M PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 timeout 1200 uv run python scripts/stay_in_touch/hand_cost.py --task CoDe-Finger-Walk-$H \
    --num_envs $N --output $R/hand_cost_${H}_m${M}_n$N.json physics=newton_mjwarp > $R/hand_cost_${H}_m${M}_n$N.out 2>&1
  echo "$H mccd$M n$N exit $? $(python3 -c "import json;d=json.load(open('$R/hand_cost_${H}_m${M}_n$N.json'));print({k:d[k] for k in d if k in ('env_steps_per_s','ms_per_control_step','contacts_per_env','gpu_mem_MB')})" 2>/dev/null)"
done; done
