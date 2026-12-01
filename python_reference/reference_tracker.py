#!/usr/bin/env python3
"""Independent Python reference tracker.

A separate implementation of the specification the C++ tracker
implements (chi-square-gated global nearest neighbor association, a
constant-velocity Kalman filter, M-of-N confirm/delete), written from
scratch in pure Python with no shared code. Where it must match the C++
side it matches by specification: the chi-square gate is a published
constant, the M-of-N windows are tracker parameters.

Association specification (both sides): inside each connected component
of the gate graph, choose the set of one-to-one (track, detection) pairs
that minimizes

    sum(cost of each chosen pair) + NON_ASSIGNMENT_COST * (unassigned tracks + unassigned detections)

where a pair's cost is d^2 + ln det(S) (squared Mahalanobis distance plus
the log-determinant of the track's innovation covariance, the negative
log-likelihood up to a constant), a pair is gated when d^2 is under the
chi-square 99% threshold, and only gated pairs may be chosen. The C++ side solves this with the Hungarian algorithm
on a padded square matrix. This file solves it with a different algorithm,
successive shortest paths on a min-cost flow network (Bellman-Ford on the
residual graph), stopping when the next augmenting path no longer lowers
the total. tests/test_reference_tracker.py checks that solver against
exhaustive enumeration of every partial matching on random small graphs.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field

CHI_SQUARE_GATE_99_2DOF = 9.21034
CONFIRM_WINDOW_N = 5
CONFIRM_HITS_M = 3
DELETE_CONSECUTIVE_MISSES = 3
PROCESS_NOISE_DENSITY = 4.0
MEASUREMENT_SIGMA_M = 50.0
DT_SECONDS = 1.0
# Cost of leaving one track or one detection of a gated component
# unassigned: half of ten times the gate. Leaving a gated pair unmatched
# costs 2 x 46.05, more than any gated pair costs (d^2 < 9.21 plus
# ln det(S), which stays under 35 for the tracks this tracker keeps alive).
NON_ASSIGNMENT_COST = 0.5 * 10.0 * CHI_SQUARE_GATE_99_2DOF


def mat4_identity():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def mat_mul(a, b):
    rows_a, cols_a = len(a), len(a[0])
    cols_b = len(b[0])
    out = [[0.0] * cols_b for _ in range(rows_a)]
    for i in range(rows_a):
        for k in range(cols_a):
            if a[i][k] == 0.0:
                continue
            for j in range(cols_b):
                out[i][j] += a[i][k] * b[k][j]
    return out


def mat_transpose(a):
    return [[a[i][j] for i in range(len(a))] for j in range(len(a[0]))]


def mat_add(a, b):
    return [[a[i][j] + b[i][j] for j in range(len(a[0]))] for i in range(len(a))]


def mat_vec(a, v):
    return [sum(a[i][k] * v[k] for k in range(len(v))) for i in range(len(a))]


def mat2_inv(s):
    det = s[0][0] * s[1][1] - s[0][1] * s[1][0]
    inv_det = 0.0 if det == 0.0 else 1.0 / det
    return [[s[1][1] * inv_det, -s[0][1] * inv_det], [-s[1][0] * inv_det, s[0][0] * inv_det]]


class KalmanCV:
    """Constant-velocity Kalman filter, state = [x, y, vx, vy].

    Same discrete white-noise-acceleration process model as the C++ side
    (it is the standard nearly-constant-velocity model, not an
    implementation detail copied across languages).
    """

    def __init__(self, x, y, vx, vy):
        self.x = [x, y, vx, vy]
        pos_var = MEASUREMENT_SIGMA_M ** 2
        vel_var = 400.0 ** 2
        self.p = [[0.0] * 4 for _ in range(4)]
        self.p[0][0] = pos_var
        self.p[1][1] = pos_var
        self.p[2][2] = vel_var
        self.p[3][3] = vel_var

    def predict(self, dt):
        f = mat4_identity()
        f[0][2] = dt
        f[1][3] = dt
        self.x = mat_vec(f, self.x)

        dt2, dt3, dt4 = dt * dt, dt ** 3, dt ** 4
        q = [[0.0] * 4 for _ in range(4)]
        q[0][0] = PROCESS_NOISE_DENSITY * dt4 / 4.0
        q[0][2] = q[2][0] = PROCESS_NOISE_DENSITY * dt3 / 2.0
        q[2][2] = PROCESS_NOISE_DENSITY * dt2
        q[1][1] = PROCESS_NOISE_DENSITY * dt4 / 4.0
        q[1][3] = q[3][1] = PROCESS_NOISE_DENSITY * dt3 / 2.0
        q[3][3] = PROCESS_NOISE_DENSITY * dt2

        fp = mat_mul(f, self.p)
        fpft = mat_mul(fp, mat_transpose(f))
        self.p = mat_add(fpft, q)

    def innovation(self, det):
        h = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]]
        hx = [self.x[0], self.x[1]]
        y = [det[0] - hx[0], det[1] - hx[1]]
        hp = mat_mul(h, self.p)
        ht = mat_transpose(h)
        hpht = mat_mul(hp, ht)
        r = [[MEASUREMENT_SIGMA_M ** 2, 0.0], [0.0, MEASUREMENT_SIGMA_M ** 2]]
        s = mat_add(hpht, r)
        return y, s

    def update(self, y, s):
        h = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]]
        ht = mat_transpose(h)
        pht = mat_mul(self.p, ht)
        s_inv = mat2_inv(s)
        k = mat_mul(pht, s_inv)
        correction = mat_vec(k, y)
        self.x = [self.x[i] + correction[i] for i in range(4)]
        kh = mat_mul(k, h)
        i_minus_kh = mat4_identity()
        for i in range(4):
            for j in range(4):
                i_minus_kh[i][j] -= kh[i][j]
        self.p = mat_mul(i_minus_kh, self.p)


@dataclass
class Track:
    id: int
    status: str = "tentative"  # tentative | confirmed | deleted
    kf: KalmanCV = None
    hit_history: list = field(default_factory=list)
    consecutive_misses: int = 0


def solve_component_min_cost_flow(track_ids, det_ids, cost):
    """Optimal partial matching for one gated component (see the module
    docstring for the objective), by successive shortest paths.

    Network: source -> each track (capacity 1, cost 0), track -> detection
    for every gated pair (capacity 1, cost = pair cost - 2 * NON_ASSIGNMENT_COST,
    i.e. negative), each detection -> sink (capacity 1, cost 0). Each
    augmentation adds one more matched pair at the cheapest marginal cost;
    marginal costs never decrease, so the first augmenting path whose cost
    is not negative means no further pair can lower the objective.
    """
    nodes = ["S"] + [("t", t) for t in track_ids] + [("d", d) for d in det_ids] + ["T"]
    index = {n: i for i, n in enumerate(nodes)}
    n = len(nodes)
    # edge list: [to, capacity, cost, reverse edge index]
    graph = [[] for _ in range(n)]

    def add_edge(u, v, c):
        graph[u].append([v, 1, c, len(graph[v])])
        graph[v].append([u, 0, -c, len(graph[u]) - 1])

    src, snk = index["S"], index["T"]
    for t in track_ids:
        add_edge(src, index[("t", t)], 0.0)
    for d in det_ids:
        add_edge(index[("d", d)], snk, 0.0)
    for (t, d), c in sorted(cost.items()):
        add_edge(index[("t", t)], index[("d", d)], c - 2.0 * NON_ASSIGNMENT_COST)

    while True:
        dist = [math.inf] * n
        prev = [None] * n
        dist[src] = 0.0
        for _ in range(n - 1):  # Bellman-Ford: the residual graph has negative edges
            changed = False
            for u in range(n):
                if dist[u] == math.inf:
                    continue
                for ei, (v, cap, c, _rev) in enumerate(graph[u]):
                    if cap > 0 and dist[u] + c < dist[v]:
                        dist[v] = dist[u] + c
                        prev[v] = (u, ei)
                        changed = True
            if not changed:
                break
        if dist[snk] == math.inf or dist[snk] >= 0.0:
            break
        v = snk
        while v != src:
            u, ei = prev[v]
            edge = graph[u][ei]
            edge[1] -= 1
            graph[v][edge[3]][1] += 1
            v = u

    result = []
    for t in track_ids:
        for v, cap, _c, _rev in graph[index[("t", t)]]:
            node = nodes[v]
            if isinstance(node, tuple) and node[0] == "d" and cap == 0:
                result.append((t, node[1]))
    return result


def connected_components(edges, track_ids, det_ids):
    parent = {}

    def find(x):
        while parent.setdefault(x, x) != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    for t, d, _ in edges:
        union(("t", t), ("d", d))

    groups = {}
    for t, d, cost in edges:
        root = find(("t", t))
        groups.setdefault(root, {"tracks": set(), "dets": set(), "cost": {}})
        groups[root]["tracks"].add(t)
        groups[root]["dets"].add(d)
        groups[root]["cost"][(t, d)] = cost
    return list(groups.values())


class TrackManager:
    def __init__(self):
        self.tracks: list[Track] = []
        self.next_id = 1
        # Association statistics, reported by run_dense_oracle_comparison.py.
        self.components = 0
        self.components_without_full_matching = 0  # matched < min(tracks, detections)
        self.largest_component = 0

    def process_scan(self, scan_id, detections):
        for t in self.tracks:
            if t.status != "deleted":
                t.kf.predict(DT_SECONDS)

        edges = []
        for ti, t in enumerate(self.tracks):
            if t.status == "deleted":
                continue
            # The innovation covariance depends only on the track, so it is
            # inverted once per track instead of once per (track, detection).
            _, s = t.kf.innovation((t.kf.x[0], t.kf.x[1]))
            s_inv = mat2_inv(s)
            log_det_s = math.log(s[0][0] * s[1][1] - s[0][1] * s[1][0])
            px, py = t.kf.x[0], t.kf.x[1]
            for di, det in enumerate(detections):
                y0, y1 = det[0] - px, det[1] - py
                m2 = y0 * (s_inv[0][0] * y0 + s_inv[0][1] * y1) + y1 * (s_inv[1][0] * y0 + s_inv[1][1] * y1)
                if m2 < CHI_SQUARE_GATE_99_2DOF:
                    # gate on d^2, assign on the negative log-likelihood d^2 + ln det(S)
                    edges.append((ti, di, m2 + log_det_s))

        groups = connected_components(edges, list(range(len(self.tracks))), list(range(len(detections))))
        assignments = []
        for g in groups:
            pairs = solve_component_min_cost_flow(sorted(g["tracks"]), sorted(g["dets"]), g["cost"])
            assignments.extend(pairs)
            self.components += 1
            if len(pairs) < min(len(g["tracks"]), len(g["dets"])):
                self.components_without_full_matching += 1
            self.largest_component = max(self.largest_component, len(g["tracks"]) + len(g["dets"]))

        track_hit = [False] * len(self.tracks)
        det_used = [False] * len(detections)
        for ti, di in assignments:
            t = self.tracks[ti]
            y, s = t.kf.innovation(detections[di])
            t.kf.update(y, s)
            track_hit[ti] = True
            det_used[di] = True

        for ti, t in enumerate(self.tracks):
            if t.status == "deleted":
                continue
            hit = track_hit[ti]
            t.hit_history.append(hit)
            if len(t.hit_history) > CONFIRM_WINDOW_N:
                t.hit_history.pop(0)
            t.consecutive_misses = 0 if hit else t.consecutive_misses + 1

            if t.status == "tentative":
                hits = sum(t.hit_history)
                if hits >= CONFIRM_HITS_M:
                    t.status = "confirmed"
                elif len(t.hit_history) >= CONFIRM_WINDOW_N and hits < CONFIRM_HITS_M:
                    t.status = "deleted"
            elif t.status == "confirmed":
                if t.consecutive_misses >= DELETE_CONSECUTIVE_MISSES:
                    t.status = "deleted"

        for di, det in enumerate(detections):
            if det_used[di]:
                continue
            nt = Track(id=self.next_id, status="tentative", kf=KalmanCV(det[0], det[1], 0.0, 0.0))
            nt.hit_history.append(True)
            self.next_id += 1
            self.tracks.append(nt)

        self.tracks = [t for t in self.tracks if t.status != "deleted"]

        confirmed_ids = sorted(t.id for t in self.tracks if t.status == "confirmed")
        num_tentative = sum(1 for t in self.tracks if t.status == "tentative")
        return scan_id, confirmed_ids, num_tentative


def read_scan_log(path):
    """Independent parser for the same whitespace-delimited RADAR_SCAN_LOG
    text format the C++ side reads and writes (see replay.hpp)."""
    scans = []
    with open(path, "r") as f:
        tokens = f.read().split()
    i = 0
    if i < len(tokens) and tokens[i] == "RADAR_SCAN_LOG":
        i += 2  # skip the header and its version token
    while i < len(tokens):
        assert tokens[i] == "SCAN", f"expected SCAN, got {tokens[i]!r}"
        scan_id = int(tokens[i + 1])
        i += 3  # SCAN, scan_id, timestamp
        count = int(tokens[i])
        i += 1
        dets = []
        for _ in range(count):
            x, y = float(tokens[i]), float(tokens[i + 1])
            dets.append((x, y))
            i += 2
        scans.append((scan_id, dets))
    return scans


def canonical_line(scan_id, confirmed_ids, num_tentative):
    return f"S {scan_id} C{len(confirmed_ids)} T{num_tentative} IDS:{','.join(str(x) for x in confirmed_ids)}\n"


def run_over_log(path, manager=None):
    tm = manager if manager is not None else TrackManager()
    lines = []
    for scan_id, dets in read_scan_log(path):
        sid, confirmed_ids, num_tentative = tm.process_scan(scan_id, dets)
        lines.append(canonical_line(sid, confirmed_ids, num_tentative))
    return lines


if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("usage: reference_tracker.py <in_scan_log> <out_track_log>", file=sys.stderr)
        sys.exit(2)
    out_lines = run_over_log(sys.argv[1])
    with open(sys.argv[2], "w") as f:
        f.writelines(out_lines)
    print(f"processed {len(out_lines)} scans from {sys.argv[1]}")
