#!/usr/bin/env python3
"""Dense oracle comparison: records full-scale sessions with the C++
simulator (`radar_cli record`, 500 targets with clutter and missed
detections), tracks each one with `radar_cli track` and with the
independent Python reference tracker, and diffs the two canonical track
histories line by line.

The 120-scenario comparison (run_oracle_comparison.py) uses 3 to 8
well-separated targets, where almost every gated component is a single
track and a single detection. This one runs at the density the latency
benchmark uses, where new tentative tracks (wide velocity prior, gates
over a kilometer across) chain many tracks and detections into one
component, and where some components have no matching that covers their
smaller side.

Usage:
    python3 run_dense_oracle_comparison.py --cli build/radar_cli --scans 500 \
        --targets 500 --seeds 1 2 --work-dir /tmp/dense --report dense_oracle.txt
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from reference_tracker import TrackManager, run_over_log  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cli", required=True)
    ap.add_argument("--scans", type=int, default=500)
    ap.add_argument("--targets", type=int, default=500)
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2])
    ap.add_argument("--work-dir", required=True)
    ap.add_argument("--report", required=True)
    args = ap.parse_args()

    os.makedirs(args.work_dir, exist_ok=True)
    out = []
    all_ok = True
    total_lines = 0
    for seed in args.seeds:
        log_path = os.path.join(args.work_dir, f"dense_seed{seed}.scanlog")
        cpp_path = os.path.join(args.work_dir, f"dense_seed{seed}.cpp_tracks.log")
        subprocess.run([args.cli, "record", log_path, str(args.scans), str(args.targets), str(seed)],
                       check=True, capture_output=True)
        subprocess.run([args.cli, "track", log_path, cpp_path], check=True, capture_output=True)
        with open(cpp_path) as f:
            cpp_lines = f.readlines()

        tm = TrackManager()
        py_lines = run_over_log(log_path, tm)

        same = py_lines == cpp_lines
        all_ok &= same
        total_lines += len(cpp_lines)
        first_diff = next((k for k in range(min(len(py_lines), len(cpp_lines))) if py_lines[k] != cpp_lines[k]),
                          None if same else min(len(py_lines), len(cpp_lines)))
        last = cpp_lines[-1].split()
        out.append(
            f"seed={seed} scans={len(cpp_lines)} identical={'yes' if same else 'no'}"
            + ("" if same else f" first_diff_line={first_diff}")
            + f" final_confirmed={last[2][1:]} tracks_spawned={tm.next_id - 1}"
            f" gated_components={tm.components} components_without_full_matching={tm.components_without_full_matching}"
            f" largest_component_nodes={tm.largest_component}"
        )

    header = (f"DENSE_ORACLE_COMPARISON: {sum(1 for l in out if 'identical=yes' in l)} of {len(out)} sessions "
              f"identical ({args.targets} targets, {args.scans} scans each, {total_lines} scan lines compared)")
    with open(args.report, "w") as f:
        f.write(header + "\n")
        for line in out:
            f.write(line + "\n")
    print(header)
    for line in out:
        print(line)
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
