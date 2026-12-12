"""Check continuous segments independently of grid construction and A*."""

import math
from itertools import pairwise

import numpy as np


def vector(value):
    p = np.asarray(value, dtype=float)
    if p.shape != (3,) or not np.isfinite(p).all():
        raise ValueError("Expected three finite coordinates")
    return p


def validate_inputs(room, obstacles, occupied, pipe, clearance):
    if (vector(room) <= 0).any() or clearance < 0 or not math.isfinite(clearance):
        raise ValueError("Invalid room or clearance")
    if pipe["radius"] <= 0 or not math.isfinite(pipe["radius"]):
        raise ValueError("Invalid pipe radius")
    vector(pipe["start"])
    vector(pipe["end"])
    for box in obstacles:
        if np.any(vector(box["max"]) <= vector(box["min"])):
            raise ValueError("Nonpositive box extent")
    for a, b, r in occupied:
        if r <= 0 or not math.isfinite(r) or np.count_nonzero(vector(b) - vector(a)) != 1:
            raise ValueError("Invalid occupied pipe segment")


def _gap(a, b, c, d):
    """L-infinity gap of two closed axis-aligned sets."""
    return float(
        np.maximum(np.minimum(a, b) - np.maximum(c, d), np.minimum(c, d) - np.maximum(a, b)).max()
    )


def validate_path(room, obstacles, occupied, pipe, waypoints, clearance) -> list[str]:
    try:
        validate_inputs(room, obstacles, occupied, pipe, clearance)
        points = [vector(p) for p in waypoints]
    except (KeyError, ValueError, TypeError) as exc:
        return [str(exc)]
    if (
        len(points) < 2
        or not np.array_equal(points[0], pipe["start"])
        or not np.array_equal(points[-1], pipe["end"])
    ):
        return ["endpoint mismatch"]
    errors = []
    margin = pipe["radius"] + clearance
    if any((p < margin - 1e-12).any() or (p > vector(room) - margin + 1e-12).any() for p in points):
        errors.append("room clearance")
    segments = list(pairwise(points))
    for i, (a, b) in enumerate(segments):
        if np.count_nonzero(b - a) != 1:
            errors.append("diagonal or zero length")
            continue
        if i and np.dot(a - points[i - 1], b - a) < 0:
            errors.append("reversal")
        for o in obstacles:
            if _gap(a, b, o["min"], o["max"]) <= margin + 1e-10:
                errors.append("obstacle clearance")
        for c, d, r in occupied:
            if _gap(a, b, c, d) <= margin + r + 1e-10:
                errors.append("pipe clearance")
        for c, d in segments[: max(0, i - 1)]:
            if _gap(a, b, c, d) <= 1e-10:
                errors.append("self intersection")
    return errors
