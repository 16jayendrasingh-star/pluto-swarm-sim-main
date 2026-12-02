#!/usr/bin/env bash
# Restore every file backed up as <file>.bak_<TAG> in this repo (code, configs, CLAUDE.md).
#   ./tools/revert_backup.sh allfix_040538          -> list what would be restored (dry run)
#   ./tools/revert_backup.sh allfix_040538 --apply  -> restore (the current files are kept as <file>.bak_undo_<TAG>)
set -euo pipefail
TAG="${1:?usage: $0 <backup tag, e.g. allfix_040538> [--apply]}"
cd "$(dirname "$0")/.."
mapfile -t BAKS < <(find . -path ./logs -prune -o -path ./log -prune -o -path ./build -prune -o -path ./install -prune -o -path ./d455f_aruco -prune \
                      -o -type f -name "*.bak_${TAG}" -print | sort)
[ "${#BAKS[@]}" -gt 0 ] || { echo "no *.bak_${TAG} files found"; exit 1; }
for b in "${BAKS[@]}"; do
  f="${b%.bak_${TAG}}"
  if [ "${2:-}" = "--apply" ]; then
    [ -f "$f" ] && cp -p "$f" "$f.bak_undo_${TAG}"
    cp -p "$b" "$f"
    echo "restored $f"
  else
    echo "would restore $f"
  fi
done
[ "${2:-}" = "--apply" ] || echo "(dry run: add --apply to restore)"
