#!/usr/bin/env bash
# Regenerates the deterministic results and diffs every produced file
# against the committed copy in docs/deterministic/. Exit status 1 on any
# difference.
#
#   scripts/check_deterministic.sh [build_dir=build]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT

"$ROOT/scripts/reproduce.sh" "${1:-$ROOT/build}" "$OUT"

status=0
for f in "$OUT"/*; do
  name="$(basename "$f")"
  if diff -u "$ROOT/docs/deterministic/$name" "$f"; then
    echo "same: $name"
  else
    echo "DIFFERENT: $name"
    status=1
  fi
done
exit $status
