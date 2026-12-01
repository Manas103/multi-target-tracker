# Design notes

This is the long form behind [README.md](README.md): how each layer works, why it is built
that way, what testing it found, and every measured result with the file it came from.
Deterministic results live in `docs/deterministic/` and are regenerated and diffed by CI on
every push (`scripts/check_deterministic.sh`). Timings live in `docs/timing/` and are not
checked by CI, because they depend on the machine.

## 1. The system

```
 sensor plots                 tracking core (radar::)                         track stream
 ------------                 -----------------------                         ------------
 radar sim (Pd, clutter) --+
 ADS-B DF17 encode/decode -+-> one merged scan -> SPSC ring -> gate -> GNN -> Kalman -> M-of-N --+-> canonical log + SHA-256
 AIS-style vessel reports -+   per tick           (2 threads)  (chi2)  (Hungarian)              +-> CoT XML events
                                                                                                 +-> store-and-forward link

 scenario mining (autolabel::, maneuver_search/)
 -----------------------------------------------
 agent trajectories -> grid prefilter -> 11 event predicates -> event log (TSV, SQLite)
                                                                -> 220,000 maneuver segments -> embedding -> HNSW index
                                                                                                 +-> top-10 similar maneuvers
                                                                                                 +-> 1-NN novelty score
```

Three layers, one repository:

1. **Tracking core** (`include/radar/`, `src/{tracker,kalman,assignment,detection_sim,replay,sha256}.cpp`,
   `src/main.cpp` = `radar_cli`). Detections in, tracks out, once per 1 s scan.
2. **Multi-sensor fusion and delivery** (`include/fusion/`, `src/fusion_main.cpp` = `fusion_cli`).
   Three simulated feeds merged into one scan for the same tracker, and the confirmed tracks
   published as Cursor-on-Target events over a lossy link with an outage.
3. **Scenario mining** (`include/autolabel/`, `src/autolabel_*.cpp` = `autolabel_cli`, and the
   Python package `maneuver_search/`). Labels behavioral events in logged agent trajectories,
   then indexes maneuvers for similarity search and novelty detection.

Every layer has an independent Python reimplementation in `python_reference/` that shares no
code with the C++ side, only input files, and the CI diffs the two.

What ties the layers together is a shared discipline more than shared data: seeded
simulation, a canonical text output for every run, a SHA-256 over it, and an independent
oracle. Section 9 says plainly where the layers do not connect (the miner does not consume the
tracker's output).

## 2. Tracking core

**Per scan:** predict every live track one step with a constant-velocity Kalman filter
(discrete white-noise acceleration, q = 4 m^2/s^3, measurement sigma 50 m); gate every
(track, detection) pair with the chi-square test d^2 < 9.21 (99%, 2 degrees of freedom); split
the gate graph into connected components with union-find; solve each component's assignment
with the Hungarian algorithm (O(n^3), potentials formulation); update associated tracks; run
M-of-N bookkeeping (confirm at 3 hits in the last 5 scans, delete a confirmed track after 3
consecutive misses, drop a tentative track that cannot reach 3 of 5); spawn a tentative track
for every unassociated detection. Track ids are never reused.

**Assignment objective.** Inside a component, a gated pair costs `c`, a same-component pair
that is not gated costs `R = 10 x 9.21`, and padding rows or columns (when tracks and
detections differ in number) cost `R / 2`. The number of padding cells is fixed by the
matrix shape, so the solver minimizes `sum(c) - R x (pairs used)` plus a constant: each gated
pair is worth `R - c`. That is the standard "fixed cost per unassigned track and per
unassigned detection" GNN formulation, which the Python oracle states directly and solves a
different way (section 6).

**Association cost: `d^2 + ln det(S)`, not `d^2`.** Gating uses the squared Mahalanobis
distance `d^2`. The assignment cost adds the log-determinant of the track's innovation
covariance `S`, which makes the cost the negative log-likelihood of the detection (up to a
constant). Section 7.1 is the bug that made this necessary.

**Why components, not one big matrix.** Tracks and detections that share no gate edge with
anything outside their component cannot change each other's optimal assignment, so solving
per component is exact and far cheaper when targets are well separated. The catch is track
initiation: a new tentative track has a 400 m/s velocity prior, so its gate is over 1.2 km
wide, and on the first scans of a 500-target session most tracks and detections chain into
one component (941 nodes on seed 1, `docs/deterministic/tracker_oracle_dense.txt`).

**Two threads, one lock-free ring.** `radar_cli` runs detection generation (or log replay) on
one thread and tracking on another, connected by a single-producer single-consumer ring
(`spsc_ring.hpp`): a fixed power-of-two array with an atomic head and tail, release stores
when publishing, acquire loads before reading, relaxed loads of each side's own index. One
producer and one consumer only, so there is no CAS loop and no ABA problem. The tracker's
output never depends on thread timing: the canonical log is written in scan order by the one
tracking thread.

**Record and replay.** `radar_cli record` runs the live two-thread pipeline from the simulator
and writes every scan's detections to a text log (`RADAR_SCAN_LOG v1`, 10 significant digits).
`radar_cli track` replays a log through the same pipeline. Each run writes one canonical line
per scan (scan id, confirmed and tentative counts, sorted confirmed ids) and hashes the
concatenation with a self-contained SHA-256. Two properties are checked
(`docs/deterministic/tracker_replay.txt`): replaying the same log twice gives the same hash,
and the live run that produced the log has the same hash as the replay of the log, so
writing coordinates to 10 significant digits never changes a track decision on this session.

**Soak with a virtual clock.** `radar_cli soak` runs 21,600 scans (6 hours at 1 Hz) back to
back. A `VirtualClock` supplies the scan timestamps and the producer's pacing, so nothing
sleeps; each scan's `process_scan()` is still timed with `std::chrono::steady_clock` and
checked against the 1 s budget. What is virtual is the waiting between scans, not the work
or the deadline check.

## 3. Multi-sensor fusion and delivery

**Feeds.** `FusionScenario` composes three simulators and merges their output into one
`radar::ScanMessage` per tick for the same `TrackManager`:

- radar: the core's `DetectionSimulator` (surface targets up to 15 m/s, 50 m noise; Pd = 1 and
  no clutter in fused scenarios, since clutter is covered by the core's own tests);
- ADS-B: simulated aircraft up to 230 m/s per axis. Each position goes through a real Mode S
  DF17 airborne-position encode and decode: CRC-24 (generator 0xFFF409) and CPR position
  encoding, then local CPR decode against the ground station's known position. The tracker
  only ever sees the decoded position;
- AIS: vessels up to 7.7 m/s reported with the fields of an AIS class A position report (MMSI,
  position, speed and course over ground), 20 m position noise.

All positions are projected into the same local tangent plane (equirectangular, accurate
enough over the 20 km scenario area). The tracker is blind to source; `detection_source` is
kept beside the scan only for reporting.

**Why local CPR decode.** Global decode needs a matched even/odd frame pair within 10 s;
local decode needs one frame plus a reference position within about half a CPR zone, which a
ground station tracking a bounded area has.

**Cursor-on-Target output.** `fusion_cli publish-cot` writes one CoT 2.0 event (event, point,
detail, contact, track) per confirmed track per scan. `python_reference/validate_cot.py`
validates each file with lxml against `cot_event.xsd` (written for this repository to match
the published event structure) and checks latitude, longitude, course and speed ranges, which
`xs:double` cannot express. Course is derived from the track's velocity estimate. One event:
`docs/sample_cot_event.cot`.

**Store-and-forward over a degraded link.** `DegradedLink` models 64 kbps (a byte budget that
accrues only while the link is up, so recovery cannot burst), 20% random loss, and one
scheduled outage. `StoreAndForwardSender` keeps every message queued until acknowledged and
retries every 5 s. The ACK crosses an independent 20% loss roll, so a message can be
delivered, lose its ACK, and be delivered again; `ReceiverLedger` applies each GUID once.
The soak checks loss and duplication by set comparison: every enqueued GUID must be in the
applied set, no GUID may be applied twice, and no applied GUID may be unknown; the command
exits nonzero otherwise. A fixed retransmit interval was kept over adaptive backoff: backoff
would lower the duplicate count without changing what the test shows.

## 4. Scenario mining

**Event labeling (`autolabel::`).** Agents (vehicles, cyclists, pedestrians) move on closed-form
trajectories: `pose_at(agent, t)` is cruise motion plus scripted lane shifts and speed pulses,
each an O(1) correction, so evaluating any agent at any time step costs the same. Eleven event
predicates are built from five shared primitives (lateral offset from the lane centerline,
heading difference, sustained acceleration, straight-line path-intersection time gap, passing
distance): lane change, merge (lane change inside a merge zone), cut-in (lane change ending
ahead of another agent; both role orders are tried), crossing paths, unprotected turn (heading
deviation timed with a crossing, not a real arc), hard brake, high acceleration, close
proximity, cyclist-vehicle close approach, pullover, and pickup/dropoff approach (pullover
inside a declared zone). Per-time-step hits are merged into events when they are within 10
steps of each other.

**Pairwise scan and grid prefilter.** The pairwise predicates only run for pairs whose uniform
grid cells (12 m) are adjacent at that time step: one integer subtraction and two
comparisons per pair. The time range is split across worker threads; each thread writes its
own hit list and counters, merged after join, so the result does not depend on the thread
count (`Miner.ThreadCountDoesNotChangeScanCount`).

**Corpora.** A 20-segment validation corpus with one planted instance of each maneuver per
segment plus background traffic; a 150-agent, 100,000-step corridor used only to count scan
work and prefilter drops; and a 220,000-segment mining corpus with one agent and one randomly
chosen maneuver (lane change, pullover or pickup/dropoff approach) per segment, randomized in
lane-shift size, speed and deceleration. Events load into SQLite with indexes on segment and
class (`python_reference/events_to_sqlite.py`).

**Maneuver similarity search (`maneuver_search/`).** Each mined segment gets one label, the
most specific class that fired (pickup/dropoff approach, then pullover, then lane change;
every pullover is geometrically also a lane change). The embedding has six features: base
speed, lane-shift size, maneuver duration, ends-in-stop, end speed, inside-the-pickup-zone.
The four continuous ones get Gaussian measurement noise (sigmas in `features.py`, scaled by
`noise_scale`) before standardization; relevance labels are computed from the noise-free
values. hnswlib indexes the vectors (L2, M = 16, ef_construction = 200, ef_search = 64, built
single-threaded with a fixed seed). A result is relevant to a query when both have the same
label and their lane shift and duration are within 25% and 35% of each other
(`labeling.py`). There is no human labeling.

**Novelty detection.** The same index, inverted: a segment's novelty score is its distance to
its nearest indexed neighbor, and the threshold is the 99th percentile of the indexed
segments' own nearest-neighbor distances (excluding self matches). The evaluation indexes 90%
of the corpus and measures the flag rate on the 10% held out, then on injected vectors from
four bands of increasing distance from the planted distribution (`novelty.INJECTED_BANDS`).

## 5. How the results are produced

| script | what it does |
|---|---|
| `scripts/reproduce.sh [build] [out]` | every deterministic result into one directory (about 6 minutes; `SKIP_SLOW=1` about 1) |
| `scripts/check_deterministic.sh [build]` | runs reproduce.sh and diffs each output file against `docs/deterministic/` |
| `scripts/sanitizers.sh asan\|tsan <build>` | the three test binaries plus the multithreaded command-line paths under a sanitizer |
| `scripts/bench.sh [build] [out]` | latency, soak and mining-scan timings with a machine and load header |

## 6. Verification

**C++ tests.** 91 GoogleTest cases: 33 in the tracking core (linear algebra, Kalman, gating,
assignment, ring, tracker, replay), 29 in mining (predicates, prefilter, miner), 29 in fusion
(ADS-B, geo, CoT, link, store-and-forward, scenario). `docs/tests/ctest.txt`. The assignment
tests include small cost matrices with hand-computed optima, one of them a case where greedy
nearest neighbor picks the wrong pairing.

**Independent tracker oracle.** `python_reference/reference_tracker.py` reimplements gating,
the Kalman filter, M-of-N and association in pure Python. Its association solver is
successive shortest paths on a min-cost flow network (Bellman-Ford on the residual graph),
stopping when the next augmenting path no longer lowers the objective, which is a different
algorithm from the C++ Hungarian solver. `test_reference_tracker.py` checks that solver
against exhaustive enumeration of every partial matching on 400 random small graphs. Three
comparisons, each line for line on the canonical track log:

- 120 sparse scenarios (3 to 8 targets, 15 to 25 scans, generated by the Python side):
  120 of 120 identical. `docs/deterministic/tracker_oracle_sparse.txt`
- 3 dense sessions recorded by the C++ simulator (500 targets, Pd 0.97, Poisson clutter, 500
  scans each): 3 of 3 identical, 1,500 scan lines. These include components of up to 941
  nodes and 100 to 121 components per session where no matching covers the smaller side.
  `docs/deterministic/tracker_oracle_dense.txt`
- 120 fused three-feed scenarios exported by `fusion_cli` (75 of them use all three feeds):
  120 of 120 identical. `docs/deterministic/fusion_oracle.txt`

**ADS-B cross-check against ground truth.** `fusion_cli adsb-roundtrip-export` encodes 300
frames at known positions within 0.1 degree of the reference; `adsb_reference.py`
reimplements CRC-24 and local CPR decode and compares its decode with the true position, not
with the C++ decode, so a bug shared by both would still show. 300 of 300 CRCs agree and 300
of 300 positions are within 1e-3 degree (largest error 0.000097 degree, about 10.8 m, inside
CPR's quantization). `docs/deterministic/fusion_adsb_crosscheck.txt`

**Mining oracle.** `autolabel_reference.py` reimplements `pose_at` and all eleven predicates,
brute force with no prefilter, over the exported validation corpus. For each of the 220
(segment, class) combinations it compares the set of agent pairs found: 220 of 220
identical. Exact start and end steps are not compared, because each side merges per-step hits
independently. `docs/deterministic/mining_oracle.txt`

**Sanitizers.** ASan with UBSan (`-fno-sanitize-recover=all`, `halt_on_error=1`), and
ThreadSanitizer, each over all 91 tests plus the two-thread record and replay path, the
latency benchmark, the 8-thread mining scan, the mining corpus pass and the store-and-forward
soak. No reports. `docs/sanitizers/asan_ubsan.txt`, `docs/sanitizers/tsan.txt`. With the
`-fno-sanitize-recover=all` build a UBSan finding aborts the process, and the script also
fails if any sanitizer report header appears in the log, so a "clean" log cannot contain a
runtime error.

## 7. What building and testing this found

### 7.1 New tentative tracks stole detections from established tracks

The assignment cost was `d^2` alone. A new tentative track carries a 400 m/s velocity prior,
so its innovation covariance is huge and `d^2` to any nearby detection is tiny. When one
detection of an established track fell outside its 99% gate (expected about once per 100
scans), it spawned a tentative track at that position; on the next scan the tentative track
was "closer" in `d^2` to the target's detection than the established track was, took it, and
the established track missed until it was deleted. The target then continued under a new id.

How it showed up: the earlier write-up attributed 99 distinct confirmed ids from 6 targets in
the store-and-forward soak entirely to aircraft reversing direction at the edge of the
simulated area. Running the soak one feed at a time showed 2 slow radar targets (15 m/s)
producing 49 ids. A one-off instrumented run of the reference tracker (not committed) on a
3,600-scan, 1-target radar scenario found that in 42 of the 60 scans where the confirmed
track missed, its own detection was inside its gate and had gone to another track.

Fix: assignment cost `d^2 + ln det(S)` (gating unchanged), the negative log-likelihood, in
both the C++ tracker and the Python oracle. `--cost=mahalanobis` keeps the old cost for
comparison (`docs/deterministic/track_continuity.txt`, same scenarios, same seeds):

| scenario | distinct confirmed ids, old cost | new cost |
|---|---|---|
| store-and-forward soak, 2 radar targets, 3,600 scans | 49 | 3 |
| same, 2 aircraft only | 48 | 48 |
| same, 2 vessels only | 2 | 2 |
| same, all 6 targets | 99 | 53 |
| dense session, 500 targets, 500 scans | 1,993 | 602 |

The aircraft-only row does not change: those targets move at up to 230 m/s per axis and
reverse instantly at the area edge, a change no constant-velocity filter follows, so that
churn is a property of the simulator and the motion model, as the old write-up said. It was
just not the whole story.

### 7.2 The Python oracle could not check dense scenes, and was wrong on some components

The first oracle assigned by trying every permutation of the smaller side of each component
and keeping the cheapest complete matching. Two problems: it is exponential, so it could
only run on the 3 to 8 target scenarios (on a 500-target session it did not finish one
100-scan run in several minutes), and when no matching covers the smaller side it returned
no associations at all. A 3-scan hand-built case (two tracks that both gate only one
detection, a third track that gates three) gives 4 tentative tracks in C++ and 6 in the old
oracle; it is now a regression test on both sides (`Tracker.AssociatesWhenNoFullMatchingExists`,
`test_three_scan_log_matches_cpp_track_history`). The dense sessions contain 100 to 121 such
components each, so the old 120/120 agreement said nothing about the 500-target operating
point that every timing number is quoted at. The replacement (min-cost flow, section 6) is
polynomial and handles partial matchings; the dense comparison is now part of CI.

### 7.3 The committed replay hash could not be regenerated

The earlier `docs/replay_verify_output.txt` showed a hash for a session file under `/tmp`
that was never committed, and none of the combinations tried (500 scans with 500 targets
and 15 different seeds, and 14 other target counts with seed 1, including the documented
command) reproduced it. Replay determinism was only ever shown as "this file hashed the same twice". Now
`reproduce.sh` records the session from (500 scans, 500 targets, seed 1), checks live run =
replay = replay, and CI diffs the hash against the committed one on every push.

### 7.4 Numbers that were asserted, not measured

- The store-and-forward soak printed `DUPLICATE_APPLICATIONS=0` as a literal string. It is
  now counted (applied-GUID log against the applied set), alongside lost and unknown GUIDs,
  and the command fails if any is nonzero.
- Every published CoT event carried `course="0.0"`: the publisher set the field to a
  constant. Course now comes from the track's velocity, and the validator counts distinct
  course values (269 distinct values across the 348 validation events) so a constant would show.
- The earlier README quoted the mining scan at "1.02 to 1.13 billion pairs/s across four
  runs"; the committed raw file held three runs, 1.02 to 1.05.
- The maneuver-search precision@10 (0.83) and novelty catch rate (19 of 20) were each the
  result of adjusting the embedding noise and the injected vectors until the numbers landed
  near targets chosen in advance (three noise settings, three injected designs). They are
  replaced by sweeps that report every setting (section 8.2), and by two checks that do not
  depend on a chosen setting: HNSW recall against exact search, and the false-positive rate on
  held-out segments.
- The sweep also showed that retrieval never confuses classes, at any noise level (same-class
  share 1.0000): two of the six features, ends-in-stop and inside-the-pickup-zone, are
  determined by the label. Precision@10 therefore measures only how well lane shift and
  duration are matched within a class.

## 8. Measured results

### 8.1 Deterministic (CI regenerates and diffs these)

| result | value | file |
|---|---|---|
| tracker vs oracle, sparse | 120 / 120 scenarios identical | `tracker_oracle_sparse.txt` |
| tracker vs oracle, dense | 3 / 3 sessions identical, 500 targets x 500 scans | `tracker_oracle_dense.txt` |
| fused scenarios vs oracle | 120 / 120 identical, 75 use all three feeds | `fusion_oracle.txt` |
| replay | live = replay = replay, SHA-256 `2e2c0ea3...` | `tracker_replay.txt` |
| track continuity | see 7.1 | `track_continuity.txt` |
| ADS-B decode vs ground truth | 300 / 300 CRC, 300 / 300 positions within 1e-3 degree | `fusion_adsb_crosscheck.txt` |
| CoT events | 348 / 348 schema-valid, 348 / 348 in range | `fusion_cot_validation.txt` |
| store-and-forward soak (3,600 scans, 600 s outage, 64 kbps, 20% loss) | 21,588 enqueued, 21,588 applied once, 0 lost, 5,465 duplicate deliveries absorbed | `fusion_store_forward_soak.txt` |
| mining validation corpus | 611 events in 11 classes, every class present | `mining_validation.txt` |
| mining oracle | 220 / 220 (segment, class) combinations identical | `mining_oracle.txt` |
| mining replay | 2 runs, same SHA-256 | `mining_replay.txt` |
| grid prefilter | 1,394,162 of 1,117,500,000 pair-steps survive (99.875% dropped) | `mining_prefilter.txt` |
| SQLite load | 611 events, per-class counts equal the miner's | `mining_sqlite.txt` |
| maneuver corpus | 220,000 segments: 128,119 lane change, 46,096 pullover, 45,785 pickup/dropoff | `maneuver_search_eval.txt` |

All files are under `docs/deterministic/`.

The class counts in the validation corpus are not maneuver counts: close proximity (251)
includes incidental background pairs, and lane change (120) also fires for every merge,
cut-in, unprotected turn, pullover and pickup/dropoff approach, since those are built on the
lane-shift primitive.

### 8.2 Scenario mining search (deterministic)

From `docs/deterministic/maneuver_search_eval.txt`, 500 random queries, top 10 each:

| embedding noise | precision@10 | same-class share |
|---|---|---|
| 0 (exact kinematics) | 1.0000 | 1.0000 |
| 0.5x | 0.9658 | 1.0000 |
| 1x | 0.8272 | 1.0000 |
| 2x | 0.6688 | 1.0000 |
| random 10 results (baseline) | 0.2214 | |

HNSW recall@10 against exact brute-force kNN at 1x noise: 4,999 of 5,000.

Novelty, threshold at the 99th percentile of the indexed segments' 1-NN distances:

| query set | flagged novel |
|---|---|
| held-out in-distribution segments | 215 / 22,000 (0.98%) |
| injected, near band | 103 / 200 |
| injected, moderate band | 199 / 200 |
| injected, far band | 200 / 200 |
| injected, extreme band | 200 / 200 |

The held-out rate is the calibration check: a 99th-percentile threshold should flag
about 1% of unseen in-distribution data, and it flags 0.98%. The near band sits just past the
edge of the planted ranges and about half of it is caught; how far out a scene must be before
it is reliably flagged is the useful output, not any single catch rate.

### 8.3 Timings (machine-dependent, not checked by CI)

See `docs/timing/` for the raw runs and their headers (CPU, cores visible to WSL2, load
average). These were measured on a shared Windows 11 desktop (AMD Ryzen 7 7800X3D, WSL2
Ubuntu 22.04, g++ 11.4 -O3) with other applications running, so tails are noisy.

Runs of 2026-12-01 (`docs/timing/latency_bench.txt`, `soak.txt`, `mining_bench.txt`); load
average before the runs was 2.2 to 6.4 on 12 visible cores, so the tails here are mostly the
machine, not the tracker.

| measurement | result |
|---|---|
| per-scan latency, 500 targets, 10,000 scans, seeds 1 to 3 | p50 3.32 / 3.35 / 3.46 ms; p99 8.3 to 8.7 ms; worst 14.0 / 17.9 / 16.6 ms |
| 1 s deadlines missed in those 30,000 scans | 0 |
| 6-hour virtual-clock soak, 21,600 scans | 0 missed deadlines; worst scan 21.1 ms |
| grid prefilter bench, 1.12 billion pair steps, 8 threads | 1.32 to 1.40 s, 0.80 to 0.85 billion pair steps/s |

`docs/timing/earlier/` keeps the first version's files unchanged: on a quieter moment, with
the Mahalanobis-only cost, it measured p50 2.62 ms and worst 4.6 to 6.5 ms per scan, a 5.0 ms
worst scan over the soak, and 1.02 to 1.05 billion pair steps/s. Those runs predate the cost
change and are a reference for an idle machine, not a result for the current code.

### 8.4 Before and after the cost change

`latency-bench` takes `--cost=mahalanobis`, and `scripts/bench.sh` interleaves the two costs
per seed so both see the same machine state:

| seed | likelihood cost p50 / mean | Mahalanobis-only p50 / mean |
|---|---|---|
| 1 | 3.32 / 3.85 ms | 3.07 / 3.68 ms |
| 2 | 3.35 / 3.74 ms | 3.12 / 3.58 ms |
| 3 | 3.46 / 3.90 ms | 3.15 / 3.62 ms |

The new cost adds about 0.25 ms at the median, consistent across seeds. The new cost computes
one logarithm per gated pair and changes which pairs get assigned; which of the two accounts
for the difference was not profiled. The worst-case
columns (14 to 31 ms for both costs) vary more between runs than between costs and are not
compared.

## 9. Scope, stated plainly

- **No real sensors.** Every detection, frame and report is simulated from a seeded RNG. ADS-B
  frames follow the DF17 format but are produced by this repository's encoder, not received;
  AIS reports carry the fields of a real report but are not bit-level AIS/NMEA; the CoT schema
  is written to the published structure, not the official file.
- **Tracking model.** GNN, not JPDA or MHT; constant-velocity Kalman only, no IMM, so targets
  that turn hard (the simulated aircraft at the area edge) lose their tracks; all feeds tick
  together at 1 Hz rather than reporting asynchronously; the local tangent plane is
  equirectangular and good for tens of kilometers.
- **Soak.** The 6-hour soak is virtual-clock paced; it shows no scan exceeded the 1 s budget,
  not that the process ran for 6 hours.
- **Mining.** The trajectories are synthetic road-agent scripts, not the tracker's output: the
  mining layer shares the repository's conventions (seeded data, canonical logs, SHA-256,
  independent oracle) but does not consume radar tracks. The unprotected-turn predicate
  approximates a turn as a heading deviation; the 150-agent corridor is denser than any real
  scene and exists only to count scan work.
- **Search.** Six hand-chosen features, scripted relevance, no human labels; the class is
  recoverable from two boolean features, so the search is easy at the class level by
  construction. The 220,000-segment corpus has one agent and one maneuver per segment.
