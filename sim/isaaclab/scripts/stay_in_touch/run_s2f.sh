cd "$(dirname "$0")/../.."
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1; unset DISPLAY WAYLAND_DISPLAY
R=logs/stay_in_touch/s2f
for H in V1EC V1EFR V1W; do for M in 0 1; do
  CODE_MULTICCD=$M timeout 1200 uv run python scripts/stay_in_touch/dump_mjw_model.py --task CoDe-Finger-Walk-$H-Eval --num_envs 2 --output $R/mjw_model_${H}_mccd$M.json physics=newton_mjwarp > $R/dump_${H}_$M.out 2>&1; echo "dump $H $M rc=$?"
  CODE_MULTICCD=$M timeout 1800 uv run python scripts/stay_in_touch/hand_buffer.py --task CoDe-Finger-Walk-$H-Eval --num_envs 64 --output $R/hand_buffer_${H}_mccd$M.json physics=newton_mjwarp > $R/buf_${H}_$M.out 2>&1; echo "buffer $H $M rc=$?"
done; done
echo DONE
