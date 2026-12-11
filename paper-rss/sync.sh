#!/usr/bin/env bash
# Single entrypoint for paper + figure sync between cmd_framework and Overleaf (../ContactCentricDesign-RSS2027).
#
#   bash paper-rss/sync.sh                  # pull Overleaf + one-way build all figs/tables + sync bib + audit + push Overleaf
#   bash paper-rss/sync.sh fig1 fig4        # same, rebuilding only selected targets (fig1, fig2, fig3, fig4, fig5, table)
#   bash paper-rss/sync.sh --pull-only      # pull Overleaf + reverse-sync references.bib + audit only
#   bash paper-rss/sync.sh --no-build       # bidirectional Overleaf sync (pull + bib + audit + push) without rebuilding figures
#   bash paper-rss/sync.sh --no-push        # pull + build + audit locally without committing/pushing Overleaf
#   bash paper-rss/sync.sh --push-cmd       # also commit & push cmd_framework/paper/ -> origin/feature/2dof-fe
#   bash paper-rss/sync.sh -m "msg"         # custom git commit message
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
py="/home/dk/miniconda3/envs/cmd/bin/python"
if [ ! -x "$py" ]; then
  py="$(command -v python3)"
fi

do_build=1
do_push=1
pull_only=0
push_cmd=0
commit_msg=""
targets=()

while [ "$#" -gt 0 ]; do
  case "$1" in
    --pull-only)
      pull_only=1
      shift
      ;;
    --no-build)
      do_build=0
      shift
      ;;
    --no-push)
      do_push=0
      shift
      ;;
    --push-cmd)
      push_cmd=1
      shift
      ;;
    -m|--message)
      commit_msg="${2:?missing commit message}"
      shift 2
      ;;
    -h|--help)
      sed -n '2,10p' "$0" | sed 's/^# \?//'
      exit 0
      ;;
    *)
      targets+=("$1")
      shift
      ;;
  esac
done

if [ "$pull_only" -eq 1 ]; then
  exec "$py" "$here/scripts/sync_paper.py" pull
fi

if [ "$do_build" -eq 1 ] && [ "${#targets[@]}" -eq 0 ]; then
  targets=(all)
fi

args=(push --sync-bib)
if [ "$do_build" -eq 1 ]; then
  args+=(--build "${targets[@]}")
fi
if [ "$do_push" -eq 1 ]; then
  args+=(--git-push)
fi
if [ "$push_cmd" -eq 1 ]; then
  args+=(--push-cmd)
fi
if [ -n "$commit_msg" ]; then
  args+=(-m "$commit_msg")
fi

exec "$py" "$here/scripts/sync_paper.py" "${args[@]}"
