"""End-to-end run over the 220,000-segment maneuver corpus.

1. Mine the corpus with `autolabel_cli mine-corpus` and load one labeled
   segment per maneuver.
2. Retrieval: embed every segment, index with hnswlib, and measure
   precision@10 of 500 random queries against the scripted relevance rule
   (labeling.py), at four levels of simulated measurement noise. Two
   baselines per level: the share of the 10 results that merely have the
   query's class, and precision@10 of 10 random segments.
3. ANN quality: recall@10 of hnswlib against exact brute-force kNN for the
   same queries.
4. Novelty: index 90% of the segments, set the threshold at the 99th
   percentile of the indexed segments' own 1-NN distances, then report the
   flag rate on the 10% held out (in-distribution, never indexed) and on
   200 injected out-of-distribution vectors per band, nearest to farthest.

Every random choice is seeded and the index is built single-threaded, so
the whole output is deterministic.

Usage: python scripts/run_retrieval_and_novelty_eval.py [path/to/autolabel_cli]
(default: $AUTOLABEL_CLI, else build/autolabel_cli under the repo root)
"""
from __future__ import annotations

import os
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from maneuver_search.corpus_io import load_maneuver_segments, run_mine_corpus  # noqa: E402
from maneuver_search.features import build_feature_matrix  # noqa: E402
from maneuver_search.index import brute_force_top_k, build_index, query_top_k  # noqa: E402
from maneuver_search.labeling import is_relevant  # noqa: E402
from maneuver_search.novelty import (  # noqa: E402
    INJECTED_BANDS,
    calibrate_novelty_threshold,
    generate_injected_novel_raw_vectors,
    novelty_scores,
)

NUM_SEGMENTS = 220_000
SEED = 1
N_QUERIES = 500
K = 10
NOISE_SCALES = [0.0, 0.5, 1.0, 2.0]
N_INJECTED_PER_BAND = 200
HOLDOUT_FRACTION = 0.10


def find_cli() -> str:
    if len(sys.argv) > 1:
        return sys.argv[1]
    if os.environ.get("AUTOLABEL_CLI"):
        return os.environ["AUTOLABEL_CLI"]
    repo_root = Path(__file__).resolve().parents[2]
    candidate = repo_root / "build" / "autolabel_cli"
    if candidate.exists():
        return str(candidate)
    raise FileNotFoundError("autolabel_cli not found; pass its path or set AUTOLABEL_CLI")


def main() -> None:
    cli = find_cli()
    with tempfile.TemporaryDirectory() as tmp:
        corpus_path = str(Path(tmp) / "corpus.tsv")
        events_path = str(Path(tmp) / "events.tsv")
        mined = run_mine_corpus(cli, corpus_path, events_path, num_segments=NUM_SEGMENTS, seed=SEED)
        segments = load_maneuver_segments(corpus_path, events_path)

    print("autolabel_cli mine-corpus (events per class, before one-label-per-segment):")
    for line in mined.splitlines():
        line = line.split(" elapsed_s=")[0]
        if not line.rstrip().endswith(": 0"):
            print(f"  {line.strip()}")
    print(f"segments loaded: {len(segments)}")
    by_label: dict[str, int] = {}
    for s in segments:
        by_label[s.label] = by_label.get(s.label, 0) + 1
    for label, count in sorted(by_label.items()):
        print(f"  label {label}: {count}")

    n = len(segments)
    query_idx = np.random.default_rng(20261008).choice(n, size=N_QUERIES, replace=False)

    # Random-retrieval baseline: relevance of 10 random segments per query.
    rand_rng = np.random.default_rng(7)
    rand_relevant = 0
    for qi in query_idx:
        for r in rand_rng.choice(n, size=K, replace=False):
            rand_relevant += is_relevant(segments[qi], segments[r])
    print(f"\nrandom retrieval baseline precision@10: {rand_relevant}/{N_QUERIES * K} = "
          f"{rand_relevant / (N_QUERIES * K):.4f}")

    print("\nprecision@10 by embedding noise (noise_scale multiplies the per-feature sigmas in features.py)")
    for scale in NOISE_SCALES:
        matrix, scaler = build_feature_matrix(segments, rng=np.random.default_rng(SEED), noise_scale=scale)
        index = build_index(matrix)
        labels, _ = query_top_k(index, matrix[query_idx], k=K + 1)
        relevant = same_class = total = 0
        for row, qi in zip(labels, query_idx):
            for r in [r for r in row if r != qi][:K]:
                total += 1
                relevant += is_relevant(segments[qi], segments[r])
                same_class += segments[qi].label == segments[r].label
        print(f"  noise_scale={scale}: precision@10 {relevant}/{total} = {relevant / total:.4f}; "
              f"same-class share {same_class}/{total} = {same_class / total:.4f}")
        if scale == 1.0:
            matrix_at_1, scaler_at_1, labels_at_1 = matrix, scaler, labels

    # hnswlib against exact kNN, same queries, noise_scale=1.0
    exact = np.empty((N_QUERIES, K), dtype=np.int64)
    for start in range(0, N_QUERIES, 50):
        chunk = query_idx[start:start + 50]
        for j, qi in enumerate(chunk):
            d2 = np.sum((matrix_at_1 - matrix_at_1[qi]) ** 2, axis=1)
            d2[qi] = np.inf
            exact[start + j] = np.argpartition(d2, K)[:K]
    hits = 0
    for row, qi, ex in zip(labels_at_1, query_idx, exact):
        approx = [r for r in row if r != qi][:K]
        hits += len(set(approx) & set(ex.tolist()))
    print(f"\nhnswlib recall@10 vs exact kNN (noise_scale=1.0, M=16, ef_construction=200, ef_search=64): "
          f"{hits}/{N_QUERIES * K} = {hits / (N_QUERIES * K):.4f}")

    # Novelty: index 90%, hold out 10%
    perm = np.random.default_rng(99).permutation(n)
    n_hold = int(n * HOLDOUT_FRACTION)
    held, kept = perm[:n_hold], perm[n_hold:]
    nov_index = build_index(matrix_at_1[kept])
    threshold = calibrate_novelty_threshold(nov_index, matrix_at_1[kept], percentile=99.0)
    held_scores = novelty_scores(nov_index, matrix_at_1[held])
    flagged_held = int(np.sum(held_scores > threshold))
    print(f"\nnovelty index: {len(kept)} segments; "
          f"threshold = 99th percentile of indexed 1-NN distances = {threshold:.4f}")
    print(f"  held-out in-distribution segments flagged novel: {flagged_held}/{n_hold} = {flagged_held / n_hold:.4f}")
    inj_rng = np.random.default_rng(2026)
    for band in INJECTED_BANDS:
        raw = generate_injected_novel_raw_vectors(N_INJECTED_PER_BAND, inj_rng, band=band)
        scores = novelty_scores(nov_index, scaler_at_1.transform(raw).astype(np.float32))
        caught = int(np.sum(scores > threshold))
        print(f"  injected band {band}: flagged {caught}/{N_INJECTED_PER_BAND}, median score {np.median(scores):.3f}")


if __name__ == "__main__":
    main()
