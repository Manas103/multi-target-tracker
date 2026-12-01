#!/usr/bin/env bash
# Regenerates every deterministic result in docs/deterministic/ into an
# output directory. Timings are not produced here (see scripts/bench.sh).
#
#   scripts/reproduce.sh [build_dir=build] [out_dir=out/deterministic]
#
# Needs a Release build (cmake -S . -B build -DCMAKE_BUILD_TYPE=Release &&
# cmake --build build) and a Python 3 with lxml and the packages in
# maneuver_search/requirements.txt ($PYTHON, default python3).
# CI runs this and diffs the result against docs/deterministic/.
# SKIP_SLOW=1 skips the dense oracle (about 2.5 min) and the
# 220,000-segment maneuver-search run (about 2.5 min).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD="$(cd "${1:-$ROOT/build}" && pwd)"
OUT="${2:-$ROOT/out/deterministic}"
PY="${PYTHON:-python3}"
mkdir -p "$OUT"
OUT="$(cd "$OUT" && pwd)"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT
cd "$WORK"   # every tool below writes relative paths, so outputs never contain a temp dir name

RADAR="$BUILD/radar_cli"
MINE="$BUILD/autolabel_cli"
FUSION="$BUILD/fusion_cli"
REF="$ROOT/python_reference"

echo "== tracker: live run vs replay of its recorded log"
{
  rec=$("$RADAR" record session.scanlog 500 500 1)
  echo "$rec" | sed 's/^/record: /'
  "$RADAR" verify-replay session.scanlog
  live=$(echo "$rec" | awk '/informational/ {print $NF}')
  replay=$("$RADAR" track session.scanlog tracks.log | awk '/sha256/ {print $NF}')
  echo "live_run_hash=$live"
  echo "replay_hash=$replay"
  if [ "$live" = "$replay" ]; then echo "LIVE_EQUALS_REPLAY=PASS"; else echo "LIVE_EQUALS_REPLAY=FAIL"; exit 1; fi
} > "$OUT/tracker_replay.txt"

echo "== tracker: 120 sparse scenarios vs the Python oracle"
"$PY" "$REF/run_oracle_comparison.py" --cli "$RADAR" --num-scenarios 120 \
  --scenario-dir sparse --report "$OUT/tracker_oracle_sparse.txt" > /dev/null

if [ "${SKIP_SLOW:-0}" != "1" ]; then
  echo "== tracker: dense 500-target sessions vs the Python oracle"
  "$PY" "$REF/run_dense_oracle_comparison.py" --cli "$RADAR" --scans 500 --targets 500 \
    --seeds 1 2 3 --work-dir dense --report "$OUT/tracker_oracle_dense.txt" > /dev/null
fi

echo "== tracker: track continuity, likelihood cost vs Mahalanobis-only cost"
{
  echo "distinct confirmed track ids (fewer = less track churn for the same targets)"
  echo "store-forward-soak scenario: 3600 scans, seed 5, targets per feed radar/adsb/ais"
  for mix in "2 0 0" "0 2 0" "0 0 2" "2 2 2"; do
    a=$("$FUSION" store-forward-soak 3600 1200 600 $mix 5 | awk -F= '/total_confirmed_tracks/ {print $2}')
    b=$("$FUSION" store-forward-soak 3600 1200 600 $mix 5 --cost=mahalanobis | awk -F= '/total_confirmed_tracks/ {print $2}')
    echo "  mix $mix: likelihood=$a mahalanobis_only=$b"
  done
  echo "dense recorded session: 500 targets, 500 scans, seed 1"
  for cost in "" "--cost=mahalanobis"; do
    "$RADAR" track session.scanlog c.log $cost > /dev/null
    n=$(sed 's/.*IDS://' c.log | tr ',' '\n' | grep -c . || true)
    d=$(sed 's/.*IDS://' c.log | tr ',' '\n' | grep . | sort -u | wc -l)
    echo "  ${cost:---cost=likelihood}: distinct_confirmed_ids=$d confirmed_track_scans=$n"
  done
} > "$OUT/track_continuity.txt"

echo "== mining: validation corpus, replay, oracle, prefilter counts, SQLite load"
"$MINE" mine events.tsv 20 1 > "$OUT/mining_validation.txt"
cp events.tsv "$OUT/mining_validation_events.tsv"
"$MINE" verify-replay 20 1 > "$OUT/mining_replay.txt"
(cd "$REF" && "$PY" run_autolabel_oracle_comparison.py "$MINE" 20 1) > "$OUT/mining_oracle.txt"
"$MINE" bench 150 100000 8 1 | grep -v -E '^(ELAPSED_S|THROUGHPUT_PAIRS_PER_SEC)=' > "$OUT/mining_prefilter.txt"
"$PY" "$REF/events_to_sqlite.py" events.tsv events.sqlite3 > /dev/null
"$PY" - events.sqlite3 > "$OUT/mining_sqlite.txt" <<'EOF'
import sqlite3, sys
con = sqlite3.connect(sys.argv[1])
print("events loaded:", con.execute("SELECT COUNT(*) FROM events").fetchone()[0])
for cls, n in con.execute("SELECT event_class, COUNT(*) FROM events GROUP BY event_class ORDER BY event_class"):
    print(f"  {cls}: {n}")
EOF

echo "== fusion: ADS-B cross-check, fused oracle, CoT schema, store-and-forward soak"
"$FUSION" adsb-roundtrip-export frames.txt 300 7 > /dev/null
"$PY" "$REF/adsb_reference.py" frames.txt > "$OUT/fusion_adsb_crosscheck.txt"
"$PY" "$REF/run_fusion_oracle_comparison.py" --fusion-cli "$FUSION" --radar-cli "$RADAR" \
  --num-scenarios 120 --scenario-dir fused --report "$OUT/fusion_oracle.txt" > /dev/null
"$FUSION" publish-cot cot 60 2 2 2 5 > "$OUT/fusion_cot_validation.txt"
"$PY" "$REF/validate_cot.py" cot >> "$OUT/fusion_cot_validation.txt"
"$FUSION" store-forward-soak 3600 1200 600 2 2 2 5 > "$OUT/fusion_store_forward_soak.txt"

if [ "${SKIP_SLOW:-0}" != "1" ]; then
  echo "== scenario mining: 220,000-segment maneuver search and novelty"
  "$PY" "$ROOT/maneuver_search/scripts/run_retrieval_and_novelty_eval.py" "$MINE" > "$OUT/maneuver_search_eval.txt"
fi

echo "done: $OUT"
