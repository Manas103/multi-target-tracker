#!/usr/bin/env bash
# Timing runs. These numbers depend on the machine and on whatever else it
# is doing, so they are kept apart from the deterministic results and the
# header records the machine and its load at the time.
#
#   scripts/bench.sh [build_dir=build] [out_dir=out/timing]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$(cd "${1:-$ROOT/build}" && pwd)"
OUT="${2:-$ROOT/out/timing}"
mkdir -p "$OUT"

header() {
  echo "date: $(date -u +%Y-%m-%dT%H:%MZ)"
  echo "cpu: $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | sed 's/^ //'), $(nproc) logical cores visible"
  echo "kernel: $(uname -r)"
  echo "compiler: $(${CXX:-g++} --version | head -1)"
  echo "load average before run: $(cut -d' ' -f1-3 /proc/loadavg)"
}

{
  header
  echo "command: radar_cli latency-bench 10000 500 <seed> [cost], interleaved"
  for seed in 1 2 3; do
    for cost in "" "--cost=mahalanobis"; do
      echo "--- seed=$seed cost=${cost:-likelihood}"
      "$BUILD/radar_cli" latency-bench 10000 500 "$seed" $cost
    done
  done
} > "$OUT/latency_bench.txt"

{
  header
  echo "command: radar_cli soak 21600 500 1"
  "$BUILD/radar_cli" soak 21600 500 1
} > "$OUT/soak.txt"

{
  header
  echo "command: autolabel_cli bench 150 100000 8 1, three runs"
  for i in 1 2 3; do "$BUILD/autolabel_cli" bench 150 100000 8 1 | grep -E "THREADS|ELAPSED_S|THROUGHPUT|PAIRS_SCANNED|threads"; done
} > "$OUT/mining_bench.txt"

echo "done: $OUT"
