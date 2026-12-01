"""Tests for the reference tracker's association solver.

The min-cost-flow solver is checked against exhaustive enumeration of
every partial matching (each track unassigned or paired with a distinct
gated detection) on random small gate graphs, using the objective stated
in reference_tracker.py's docstring.
"""
import os
import random
import tempfile

from reference_tracker import NON_ASSIGNMENT_COST, run_over_log, solve_component_min_cost_flow


def objective(pairs, cost, n_tracks, n_dets):
    return sum(cost[p] for p in pairs) + NON_ASSIGNMENT_COST * ((n_tracks - len(pairs)) + (n_dets - len(pairs)))


def exhaustive_best(tracks, dets, cost):
    best = [float("inf")]

    def rec(i, used, chosen):
        if i == len(tracks):
            best[0] = min(best[0], objective(chosen, cost, len(tracks), len(dets)))
            return
        rec(i + 1, used, chosen)  # track i unassigned
        for d in dets:
            if d not in used and (tracks[i], d) in cost:
                rec(i + 1, used | {d}, chosen + [(tracks[i], d)])

    rec(0, frozenset(), [])
    return best[0]


def test_flow_solver_matches_exhaustive_search_on_random_graphs():
    rng = random.Random(7)
    for _ in range(400):
        tracks = list(range(rng.randint(1, 6)))
        dets = list(range(rng.randint(1, 6)))
        cost = {}
        for t in tracks:
            for d in dets:
                if rng.random() < 0.45:
                    cost[(t, d)] = rng.uniform(0.0, 9.2)
        if not cost:
            continue
        pairs = solve_component_min_cost_flow(tracks, dets, cost)
        assert len({t for t, _ in pairs}) == len(pairs)
        assert len({d for _, d in pairs}) == len(pairs)
        assert all(p in cost for p in pairs)
        got = objective(pairs, cost, len(tracks), len(dets))
        assert abs(got - exhaustive_best(tracks, dets, cost)) < 1e-9


def test_component_without_full_matching_still_associates():
    # Tracks 1 and 2 both gate only detection 1, track 3 gates all three
    # detections: no matching covers all three tracks. The best partial
    # matching pairs one of tracks 1/2 with detection 1 and track 3 with
    # detection 2 or 3. An earlier version of this oracle only searched
    # complete matchings and returned no pairs here.
    cost = {(1, 1): 1.0, (2, 1): 1.0, (3, 1): 8.0, (3, 2): 5.0, (3, 3): 6.0}
    pairs = solve_component_min_cost_flow([1, 2, 3], [1, 2, 3], cost)
    assert len(pairs) == 2
    assert (3, 2) in pairs


def test_three_scan_log_matches_cpp_track_history():
    # The same geometry as above, as a scan log: three tentative tracks,
    # then a scan whose gate graph has no full matching. tests/test_tracker.cpp
    # (Tracker.AssociatesWhenNoFullMatchingExists) asserts the C++ side
    # produces the same 4 tentative tracks.
    log = "RADAR_SCAN_LOG v1\nSCAN 1 1 3\n0 0\n600 0\n300 1100\nSCAN 2 2 3\n300 0\n300 2000\n1200 1800\n"
    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "case.log")
        with open(path, "w") as f:
            f.write(log)
        lines = run_over_log(path)
    assert lines == ["S 1 C0 T3 IDS:\n", "S 2 C0 T4 IDS:\n"]
