# Multi-Target Tracker

[![CI](https://github.com/Manas103/multi-target-tracker/actions/workflows/ci.yml/badge.svg)](https://github.com/Manas103/multi-target-tracker/actions/workflows/ci.yml)

A real-time multi-target tracking system in C++20. Sensor plots go in once per scan and
tracks come out: chi-square gating, global nearest neighbor assignment (Hungarian algorithm
per gated component), a constant-velocity Kalman filter per track, and M-of-N confirmation
and deletion, with detection and tracking on two threads joined by a lock-free ring. The same
tracker fuses three simulated feeds (radar, ADS-B frames through a real Mode S DF17 encode
and decode, AIS-style vessel reports), publishes tracks as Cursor-on-Target events, and
delivers them through a store-and-forward queue over a lossy link with a 10-minute outage. A
scenario-mining layer labels eleven kinds of behavioral events in agent trajectories and
indexes 220,000 mined maneuvers for similarity search and novelty detection. Every layer is
checked against an independent Python reimplementation, and CI regenerates every
deterministic result and diffs it against `docs/` on each push.

## Results

| check | result | raw output |
|---|---|---|
| tracker vs independent Python oracle, dense: 500 targets with clutter, 3 sessions x 500 scans | 3 / 3 identical, line for line | `docs/deterministic/tracker_oracle_dense.txt` |
| tracker vs oracle, 120 sparse scenarios; 120 fused three-feed scenarios | 120 / 120; 120 / 120 | `tracker_oracle_sparse.txt`, `fusion_oracle.txt` |
| live two-thread run vs replay of its recorded log | identical SHA-256 | `tracker_replay.txt` |
| track continuity after the cost fix, 500 targets, 500 scans | 602 distinct confirmed ids (1,993 before) | `track_continuity.txt` |
| ADS-B CRC-24 and CPR decode vs ground truth, independent decoder | 300 / 300 frames, max error 0.000097 deg (about 11 m) | `fusion_adsb_crosscheck.txt` |
| store-and-forward, 3,600 scans, 64 kbps, 20% loss, 600 s outage | 21,588 messages, 0 lost, 0 applied twice, 5,465 duplicate deliveries absorbed | `fusion_store_forward_soak.txt` |
| event miner vs brute-force Python oracle | 220 / 220 (segment, class) sets identical | `mining_oracle.txt` |
| grid prefilter on 1.12 billion agent-pair steps | 99.875% dropped before any predicate runs | `mining_prefilter.txt` |
| maneuver search, 220,000 segments | HNSW recall@10 0.9998 vs exact; precision@10 0.83 at 1x noise | `maneuver_search_eval.txt` |
| novelty, 99th-percentile threshold | 0.98% of held-out segments flagged; 199 / 200 moderate outliers | `maneuver_search_eval.txt` |
| per-scan latency, 500 targets, 10,000 scans | p50 3.3 to 3.5 ms, worst 14 to 18 ms, 0 missed 1 s deadlines (loaded desktop) | `docs/timing/latency_bench.txt` |
| sanitizers | ASan+UBSan and TSan: 91 tests plus all threaded paths, no reports | `docs/sanitizers/` |

Deterministic results are under `docs/deterministic/` and must reproduce exactly. Timings
depend on the machine (a shared desktop here) and are labeled as such in `docs/timing/`.

## What building it found

Details and before/after numbers in [DESIGN.md](DESIGN.md#7-what-building-and-testing-this-found).

- **Tentative tracks stole detections from established ones.** The assignment cost was the
  Mahalanobis distance alone, which a new track's wide covariance makes small. Two slow radar
  targets produced 49 track ids in an hour. Switched to the negative log-likelihood
  (`d^2 + ln det S`): 3 ids; 1,993 to 602 at 500 targets.
- **The Python oracle could not check the dense case.** It searched complete matchings only,
  returned nothing when none existed, and was exponential, so the 120/120 agreement covered
  only 3 to 8 targets. Rewrote it as min-cost flow; dense sessions now match line for line.
- **The committed replay hash could not be regenerated** (it came from an uncommitted file).
  The session is now recorded from a seed and CI checks the hash.
- **"0 duplicate applications" was a printed constant.** It is now counted by set comparison
  and the soak fails on any loss or duplicate.
- **Every published CoT event said course 0.** The publisher set the field to a constant.
  Course now comes from the velocity estimate; the 348 validation events carry 269 distinct
  values and the validator checks the range.

## Architecture

```
 radar sim ----+
 ADS-B DF17 ---+--> merged scan --> SPSC ring --> gate --> GNN --> Kalman --> M-of-N --> track log + SHA-256
 AIS reports --+                   (2 threads)                                       --> CoT events --> store-and-forward link

 agent trajectories --> grid prefilter --> 11 event predicates --> events (TSV, SQLite)
                                                               --> 220,000 maneuvers --> HNSW --> similar maneuvers, novelty
```

## Running it

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j4
ctest --test-dir build                          # 91 C++ tests
python3 -m pip install -r requirements.txt
AUTOLABEL_CLI=build/autolabel_cli python3 -m pytest   # 25 Python tests
scripts/check_deterministic.sh build            # regenerate docs/deterministic and diff (about 6 min)
scripts/sanitizers.sh asan build-asan           # after configuring with -DENABLE_ASAN=ON (or tsan, -DENABLE_TSAN=ON)
scripts/bench.sh build                          # timings
docker build -t multi-target-tracker . && docker run --rm multi-target-tracker
```

Single commands: `build/radar_cli latency-bench 10000 500 1`, `build/radar_cli soak`,
`build/fusion_cli store-forward-soak 3600 1200 600 2 2 2 5`, `build/autolabel_cli mine events.tsv 20 1`.

## Layout

| path | what |
|---|---|
| `include/radar/`, `src/{tracker,kalman,assignment,replay}.cpp`, `src/main.cpp` | tracking core and `radar_cli` |
| `include/fusion/`, `src/{adsb,ais_sim,scenario,cot,link_sim,store_forward}.cpp`, `src/fusion_main.cpp` | feeds, ADS-B codec, CoT, store-and-forward, `fusion_cli` |
| `include/autolabel/`, `src/autolabel_*.cpp` | event predicates, grid prefilter, threaded miner, `autolabel_cli` |
| `maneuver_search/` | embedding, HNSW index, novelty detector, evaluation (Python) |
| `python_reference/` | independent oracles: tracker, ADS-B decoder, event miner; CoT schema |
| `tests/` | GoogleTest suites |
| `scripts/`, `.github/workflows/ci.yml`, `Dockerfile` | reproduce, check, sanitizers, timings, CI |
| `docs/` | raw output behind every number here and in DESIGN.md |

## Scope

- All data is synthetic and seeded. No receiver, radar or AIS feed is involved; ADS-B frames
  are produced by this repository's encoder and the CoT schema is written to the published
  structure, not the official file.
- GNN with a constant-velocity model only (no JPDA, MHT or IMM). Simulated aircraft that
  reverse at the edge of the area still lose their tracks.
- The 6-hour soak is virtual-clock paced: real per-scan work, no real waiting.
- The mining layer runs on scripted road-agent trajectories, not on the tracker's output.
  Maneuver relevance comes from a scripted rule, not human labels, and two of the six
  features determine the class, so class-level retrieval is easy by construction.
