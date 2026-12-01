"""The "hand-labeled" relevance proxy used to measure precision@10.

There is no human labeler; relevance labels come from a fixed scripted
rule, not from a person. The rule: a candidate is
relevant to a query if both are the same maneuver class AND their
lane-shift magnitude and maneuver duration are each within a stated
relative tolerance of each other. It is a bright-line
proxy for "would a reviewer call these two maneuvers the same kind of
event", a rule rather than a judgment call.
"""
from __future__ import annotations

from maneuver_search.corpus_io import ManeuverSegment

LANE_SHIFT_RELATIVE_TOLERANCE = 0.25
DURATION_RELATIVE_TOLERANCE = 0.35


def _within_relative_tolerance(a: float, b: float, tol: float) -> bool:
    denom = max(abs(a), abs(b), 1e-6)
    return abs(a - b) / denom <= tol


def is_relevant(query: ManeuverSegment, candidate: ManeuverSegment) -> bool:
    if query.label != candidate.label:
        return False
    if not _within_relative_tolerance(query.lane_shift_m, candidate.lane_shift_m, LANE_SHIFT_RELATIVE_TOLERANCE):
        return False
    if not _within_relative_tolerance(query.duration_s, candidate.duration_s, DURATION_RELATIVE_TOLERANCE):
        return False
    return True
