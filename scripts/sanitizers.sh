#!/usr/bin/env bash
# Runs the three test suites and the multithreaded command-line paths under a
# sanitizer build, and fails if the sanitizer reports anything.
#
#   cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug -DENABLE_ASAN=ON && cmake --build build-asan
#   scripts/sanitizers.sh asan build-asan [log]
#   cmake -S . -B build-tsan -DCMAKE_BUILD_TYPE=Debug -DENABLE_TSAN=ON && cmake --build build-tsan
#   scripts/sanitizers.sh tsan build-tsan [log]
#
# ASan/UBSan: the build uses -fno-sanitize-recover=all and the options below
# set halt_on_error=1, so any finding aborts the run with a nonzero status.
# The log is also searched for sanitizer report headers, so a report that
# somehow did not abort still fails the script.
set -euo pipefail

MODE="$1"
BUILD="$(cd "$2" && pwd)"
LOG="${3:-$PWD/sanitizer_${MODE}.log}"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
cd "$WORK"

export ASAN_OPTIONS="halt_on_error=1:detect_leaks=1:abort_on_error=1"
export UBSAN_OPTIONS="halt_on_error=1:print_stacktrace=1"
export TSAN_OPTIONS="halt_on_error=1:second_deadlock_stack=1"

PREFIX=()
if [ "$MODE" = "tsan" ] && setarch "$(uname -m)" -R true 2>/dev/null; then
  # TSan needs a fixed memory layout; with ASLR on, recent kernels'
  # randomization range can collide with its shadow mapping.
  PREFIX=(setarch "$(uname -m)" -R)
fi

run() {
  echo "--- $*"
  "${PREFIX[@]}" "$@"
}

{
  echo "sanitizer=$MODE compiler=$(${CXX:-g++} --version | head -1)"
  echo "ASAN_OPTIONS=$ASAN_OPTIONS UBSAN_OPTIONS=$UBSAN_OPTIONS TSAN_OPTIONS=$TSAN_OPTIONS"
  run "$BUILD/radar_tests" --gtest_brief=1
  run "$BUILD/autolabel_tests" --gtest_brief=1
  run "$BUILD/fusion_tests" --gtest_brief=1
  # producer thread -> lock-free ring -> tracking thread
  run "$BUILD/radar_cli" record session.scanlog 200 200 1
  run "$BUILD/radar_cli" track session.scanlog tracks.log
  run "$BUILD/radar_cli" latency-bench 300 200 1
  # 8 worker threads over the pairwise scan
  run "$BUILD/autolabel_cli" bench 40 2000 8 1
  run "$BUILD/autolabel_cli" mine events.tsv 4 1
  run "$BUILD/autolabel_cli" mine-corpus corpus.tsv corpus_events.tsv 2000 1
  run "$BUILD/fusion_cli" store-forward-soak 600 200 100 2 2 2 5
  run "$BUILD/fusion_cli" publish-cot cot 20 2 2 2 5
} > "$LOG" 2>&1 || { echo "FAILED (exit $?), see $LOG"; tail -40 "$LOG"; exit 1; }

if grep -E -n "runtime error|ERROR: AddressSanitizer|ERROR: LeakSanitizer|WARNING: ThreadSanitizer|SUMMARY: (Address|Undefined|Thread)" "$LOG"; then
  echo "sanitizer reported problems, see $LOG"
  exit 1
fi
echo "SANITIZER_${MODE^^}=CLEAN (no reports, every command exited 0)" | tee -a "$LOG"
