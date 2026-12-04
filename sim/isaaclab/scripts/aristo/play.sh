#!/usr/bin/env bash
# Render a 4-env clip of an ARISTO Jenga checkpoint. The env config aims the camera at env 0 for the num_envs it was
# built with (1024), and `isaaclab play --num_envs 4` changes the grid after that, so the camera is passed here.
#   scripts/aristo/play.sh <Pull|Insert> <model.pt> [steps]
set -euo pipefail
cd "$(dirname "$0")/../.."
CAM=$(uv run python -c "
from code_isaaclab.tasks.rotate_cube.camera import env0_origin
o = env0_origin(4, 0.8); e, l = (-0.172, -0.288, 0.49), (-0.13, 0.0, 0.40)
f = lambda v: '[' + ','.join(str(round(o[i] + v[i], 4)) for i in range(3)) + ']'
print(f'env.sim.default_visualizer_cfg.eye={f(e)} env.sim.default_visualizer_cfg.lookat={f(l)}')")
env -u DISPLAY -u WAYLAND_DISPLAY PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 nice -n 19 uv run --extra rsl-rl --extra video \
  isaaclab play --rl_library rsl_rl --task "CoDe-Aristo-Jenga-$1" --num_envs 4 --checkpoint "$2" \
  --video --video_length "${3:-240}" --viz newton_gl $CAM
