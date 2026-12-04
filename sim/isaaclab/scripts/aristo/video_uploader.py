# Copyright (c) 2026, CoDe Hand.
# SPDX-License-Identifier: BSD-3-Clause

"""Upload a training run's clips (``<run>/videos/train/*.mp4``, written by ``isaaclab train --video``) to a companion
W&B run (``<run name>_videos``, same project and group) as they appear; the training run itself is held by the trainer.
Exits when ``--until`` exists (e.g. the last checkpoint) and no clip is pending.

    uv run --extra wandb python scripts/aristo/video_uploader.py --run_dir <logs/rsl_rl/.../run> --project aristo-jenga \\
        --group aristo_jenga --until <run>/model_599.pt
"""

from __future__ import annotations

import argparse
import re
import time
from pathlib import Path


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--run_dir", type=Path, required=True)
    p.add_argument("--project", default="aristo-jenga")
    p.add_argument("--group", default="aristo_jenga")
    p.add_argument("--until", type=Path, required=True)
    p.add_argument("--poll_s", type=float, default=60.0)
    a = p.parse_args()
    import wandb

    run = wandb.init(project=a.project, group=a.group, name=f"{a.run_dir.name}_videos", job_type="videos",
                     dir=str(a.run_dir.parent), config={"run_dir": str(a.run_dir)})
    done: set[str] = set()
    while True:
        clips = sorted((a.run_dir / "videos" / "train").glob("*.mp4"), key=lambda c: c.stat().st_mtime)
        for c in clips:
            if c.name in done or time.time() - c.stat().st_mtime < 20:  # still being written
                continue
            m = re.search(r"(\d+)", c.stem)
            step = int(m.group(1)) if m else len(done)
            run.log({"video/train": wandb.Video(str(c), format="mp4", caption=f"{a.run_dir.name}: env step {step}"),
                     "env_step": step})
            done.add(c.name)
            print("uploaded", c.name, flush=True)
        if a.until.exists() and all(c.name in done for c in clips):
            break
        time.sleep(a.poll_s)
    run.finish()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
