"""Inverts the same hnswlib index used for retrieval into a novelty
detector: a segment's novelty score is its distance to its single
nearest neighbor in the index, and a segment is flagged novel if that
distance exceeds a threshold calibrated from the in-distribution corpus
itself (a percentile of in-distribution 1-NN distances, excluding each
point's own self-match).

"Injected unseen scene types" are synthetic feature vectors outside
anything the three planted maneuver classes produce (see
`generate_injected_novel_raw_vectors` and INJECTED_BANDS): a larger lane
shift, a longer maneuver and a cruising speed outside the planted range,
by four different margins. They stand in for "a maneuver type the corpus
never planted"; there is no real novel driving data here.
"""
from __future__ import annotations

import numpy as np

from maneuver_search.index import ManeuverIndex


def calibrate_novelty_threshold(
    index: ManeuverIndex, in_distribution_vectors: np.ndarray, percentile: float = 99.0
) -> float:
    """1-NN distance (excluding self) for every in-distribution vector,
    then the given percentile of that distribution: the threshold above
    which a 1-NN distance is treated as novel.
    """
    labels, distances = index.index.knn_query(in_distribution_vectors, k=2)
    # column 0 is almost always the point itself (distance ~0); take
    # column 1, the true nearest DIFFERENT neighbor. Guard the rare case
    # where the self-match is not first (duplicate points) by taking the
    # max of the two, which is always the non-self distance in that case.
    nn_dist = np.where(distances[:, 0] < 1e-9, distances[:, 1], np.maximum(distances[:, 0], distances[:, 1]))
    return float(np.percentile(nn_dist, percentile))


def novelty_scores(index: ManeuverIndex, query_vectors: np.ndarray) -> np.ndarray:
    _labels, distances = index.index.knn_query(query_vectors, k=1)
    return distances[:, 0]


# Injected scene families, nearest to farthest from the planted
# distribution (planted: base speed 10-18 m/s, lane shift 1-4 lanes,
# duration about 4.5 s). Each tuple: (speed range, lane-shift range m,
# duration range s).
INJECTED_BANDS = {
    "near": ((18.5, 20.0), (14.5, 16.0), (5.5, 6.5)),
    "moderate": ((19.0, 24.0), (16.0, 21.0), (7.0, 9.5)),
    "far": ((25.0, 32.0), (22.0, 30.0), (10.0, 14.0)),
    "extreme": ((40.0, 60.0), (35.0, 70.0), (60.0, 120.0)),
}


def generate_injected_novel_raw_vectors(
    n: int, rng: np.random.Generator, band: str = "moderate"
) -> np.ndarray:
    """Raw (pre-scaling) feature vectors for a scene type the mining
    corpus never plants: a larger lane shift, a longer maneuver and a
    cruising speed outside the planted 10-18 m/s range, by an amount set
    by `band` (INJECTED_BANDS). has_stop and end_speed are kept
    internally consistent (a stopped vehicle has end_speed near 0).
    """
    (s_lo, s_hi), (l_lo, l_hi), (d_lo, d_hi) = INJECTED_BANDS[band]
    out = np.empty((n, 6), dtype=np.float32)
    for i in range(n):
        base_speed = rng.uniform(s_lo, s_hi)
        lane_shift_m = rng.uniform(l_lo, l_hi)
        duration_s = rng.uniform(d_lo, d_hi)
        has_stop = 1.0 if rng.random() < 0.5 else 0.0
        end_speed = rng.uniform(0.0, 1.0) if has_stop else base_speed
        in_pudo_zone = 1.0 if rng.random() < 0.5 else 0.0
        out[i] = [base_speed, lane_shift_m, duration_s, has_stop, end_speed, in_pudo_zone]
    return out
