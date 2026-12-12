"""Orthogonal pipe centreline search. All distances and costs in metres."""

import heapq
import math
from decimal import Decimal
from itertools import pairwise
from time import perf_counter

import numpy as np

from engine.validation import validate_inputs, validate_path, vector

MAX_CELLS = 2_000_000
DIRECTIONS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1))


def build_room_scenario(
    col_shift_x: float = 0.0, col_shift_y: float = 0.0, pipe_radius: float = 0.075
):
    room_dims = (10.0, 8.0, 3.5)
    obstacles = [
        {
            "id": "Col_C1",
            "type": "IfcColumn",
            "min": [2.75 + col_shift_x, 2.25 + col_shift_y, 0.0],
            "max": [3.25 + col_shift_x, 2.75 + col_shift_y, 3.5],
        },
        {"id": "Col_C2", "type": "IfcColumn", "min": [6.50, 2.25, 0.0], "max": [7.00, 2.75, 3.5]},
        {"id": "Col_C3", "type": "IfcColumn", "min": [2.75, 5.25, 0.0], "max": [3.25, 5.75, 3.5]},
        {"id": "Col_C4", "type": "IfcColumn", "min": [6.50, 5.25, 0.0], "max": [7.00, 5.75, 3.5]},
        {"id": "Beam_North", "type": "IfcBeam", "min": [0.0, 2.35, 3.00], "max": [10.0, 2.65, 3.5]},
        {"id": "Beam_South", "type": "IfcBeam", "min": [0.0, 5.35, 3.00], "max": [10.0, 5.65, 3.5]},
        {
            "id": "Thin_Web_Plate",
            "type": "IfcMember",
            "min": [4.85, 2.10, 1.80],
            "max": [4.92, 2.90, 2.80],
        },
    ]
    pipes = [
        {
            "id": "Pipe_ChilledWater_01",
            "system": "Chilled Water (Priority 1)",
            "radius": pipe_radius,
            "start": [0.50, 2.50, 2.25],
            "end": [9.50, 2.50, 2.25],
            "initial_path": [[0.50, 2.50, 2.25], [9.50, 2.50, 2.25]],
        },
        {
            "id": "Pipe_Sprinkler_02",
            "system": "Fire Sprinkler (Priority 2)",
            "radius": round(pipe_radius * 0.8, 3),
            "start": [3.00, 0.50, 2.50],
            "end": [3.00, 7.50, 2.50],
            "initial_path": [[3.00, 0.50, 2.50], [3.00, 7.50, 2.50]],
        },
        {
            "id": "Pipe_Return_03",
            "system": "Water Return (Priority 3)",
            "radius": round(pipe_radius * 1.2, 3),
            "start": [0.50, 5.50, 2.00],
            "end": [9.50, 5.50, 2.00],
            "initial_path": [[0.50, 5.50, 2.00], [9.50, 5.50, 2.00]],
        },
    ]
    return {"room_dims": room_dims, "obstacles": obstacles, "pipes": pipes}


def _ortho_segment_hits_box(p1, p2, bmin, bmax, margin: float) -> bool:
    smin, smax = np.minimum(p1, p2), np.maximum(p1, p2)
    return bool(np.all(smax >= np.array(bmin) - margin) and np.all(smin <= np.array(bmax) + margin))


def detect_clashes(
    obstacles: list,
    pipes: list,
    clearance: float = 0.12,
    use_routed: bool = False,
    routes: dict = None,
) -> list:
    clashes = []
    for pipe in pipes:
        if use_routed:
            if not routes or pipe["id"] not in routes or routes[pipe["id"]]["status"] != "ROUTED":
                continue
            path = routes[pipe["id"]]["waypoints"]
        else:
            path = pipe["initial_path"]
        for i in range(len(path) - 1):
            for obs in obstacles:
                if _ortho_segment_hits_box(
                    path[i], path[i + 1], obs["min"], obs["max"], clearance + pipe["radius"]
                ):
                    clashes.append(
                        {
                            "pipe_id": pipe["id"],
                            "obstacle_id": obs["id"],
                            "obstacle_type": obs["type"],
                        }
                    )
    return clashes


def _occupancy(axes, obstacles, occupied, margin):
    """Mark nodes and complete positive-axis edges by interval overlap."""
    shape = tuple(map(len, axes))
    nodes = np.zeros(shape, dtype=bool)
    edges = np.zeros((3, *shape), dtype=bool)
    boxes = [(np.array(o["min"]), np.array(o["max"]), margin) for o in obstacles]
    boxes.extend((np.minimum(a, b), np.maximum(a, b), margin + r) for a, b, r in occupied)
    for lo, hi, pad in boxes:
        first = [int(axis.searchsorted(x, "left")) for axis, x in zip(axes, lo - pad - 1e-10)]
        stop = [int(axis.searchsorted(x, "right")) for axis, x in zip(axes, hi + pad + 1e-10)]
        spans = [slice(a, b) for a, b in zip(first, stop)]
        nodes[tuple(spans)] = True
        for k in range(3):
            along = spans.copy()
            # Edge i touches [lo,hi] iff axis[i+1] >= lo and axis[i] <= hi.
            along[k] = slice(max(0, first[k] - 1), stop[k])
            edges[(k, *along)] = True
    return nodes, edges


def _search(start, goal, edges, step, penalty):
    shape = edges.shape[1:]
    initial = (start, -1)
    best = {initial: 0.0}
    parent = {}
    queue = [(0.0, 0.0, initial)]
    expanded = 0
    while queue:
        _, cost, state = heapq.heappop(queue)
        if cost > best[state]:
            continue
        pos, prev = state
        expanded += 1
        if pos == goal:
            return state, parent, expanded
        for d, (dx, dy, dz) in enumerate(DIRECTIONS):
            x, y, z = pos[0] + dx, pos[1] + dy, pos[2] + dz
            if not (0 <= x < shape[0] and 0 <= y < shape[1] and 0 <= z < shape[2]):
                continue
            nxt = (x, y, z)
            if edges[(d // 2, *(nxt if d % 2 else pos))]:
                continue
            new = cost + step + (penalty if prev >= 0 and prev != d else 0)
            child = (nxt, d)
            if new < best.get(child, math.inf):
                best[child] = new
                parent[child] = state
                h = step * (abs(x - goal[0]) + abs(y - goal[1]) + abs(z - goal[2]))
                heapq.heappush(queue, (new + h, new, child))
    return None, parent, expanded


def route_pipe_3d_astar(
    room_dims,
    obstacles,
    occupied_segments,
    pipe,
    clearance: float = 0.12,
    bend_weight: float = 1.5,
    step: float = 0.25,
) -> dict:
    start_clock = perf_counter()
    timing = dict.fromkeys(
        ("preparation", "occupancy", "search", "reconstruction", "validation"), 0.0
    )
    expanded = 0

    def result(status, reason="", waypoints=None):
        path = waypoints or []
        length = sum(math.dist(a, b) for a, b in pairwise(path))
        bends = max(0, len(path) - 2)
        return dict(
            status=status,
            reason=reason,
            waypoints=path,
            length_m=length,
            num_bends=bends,
            cost_m=length + bend_weight * bends if path else None,
            nodes_expanded=expanded,
            clearance_m=clearance,
            validated=bool(path),
            timings_ms=timing,
            solve_time_ms=1000 * (perf_counter() - start_clock),
        )

    try:
        validate_inputs(room_dims, obstacles, occupied_segments, pipe, clearance)
        if (
            not math.isfinite(step)
            or step <= 0
            or not math.isfinite(bend_weight)
            or bend_weight < 0
        ):
            raise ValueError("Require positive step and nonnegative bend weight")
        start, end = vector(pipe["start"]), vector(pipe["end"])
        room = vector(room_dims)
        margin = pipe["radius"] + clearance
        if np.any(np.minimum(start, end) < 0) or np.any(np.maximum(start, end) > room):
            return result("OUT_OF_BOUNDS")
        if np.array_equal(start, end):
            return result("IDENTICAL_ENDPOINTS")
        if np.any(np.minimum(start, end) < margin - 1e-12) or np.any(
            np.maximum(start, end) > room - margin + 1e-12
        ):
            return result("BOUNDARY_CLEARANCE")
        scale = Decimal(str(step))
        if any(Decimal(str(size)) / scale > MAX_CELLS for size in room):
            return result("GRID_TOO_LARGE")
        if any(Decimal(str(c)) % scale for c in (*start, *end)):
            return result("OFF_GRID", "Both endpoints must be exact multiples of the step")
        size = [int(Decimal(str(dim)) // scale) + 1 for dim in room]
        if math.prod(size) > MAX_CELLS:
            return result("GRID_TOO_LARGE")
    except (ValueError, TypeError, KeyError, ArithmeticError) as exc:
        return result("INVALID_INPUT", str(exc))
    axes = []
    indices = []
    for n, extent, a, b in zip(size, room, start, end):
        coords = np.arange(n) * step
        ia, ib = round(a / step), round(b / step)
        coords[ia], coords[ib] = a, b
        left = coords.searchsorted(margin - 1e-12)
        right = coords.searchsorted(extent - margin + 1e-12, "right")
        axes.append(coords[left:right])
        indices.append((int(ia - left), int(ib - left)))
    source, target = zip(*indices)
    now = perf_counter()
    timing["preparation"] = (now - start_clock) * 1000
    blocked, edges = _occupancy(axes, obstacles, occupied_segments, margin)
    timing["occupancy"] = (perf_counter() - now) * 1000
    if blocked[source] or blocked[target]:
        return result("BLOCKED_ENDPOINT")
    now = perf_counter()
    state, parent, expanded = _search(source, target, edges, step, bend_weight)
    timing["search"] = (perf_counter() - now) * 1000
    if state is None:
        return result("NO_PATH")
    now = perf_counter()
    turns = [target]
    while state in parent:
        prev = parent[state]
        if prev[1] >= 0 and state[1] != prev[1]:
            turns.append(prev[0])
        state = prev
    turns.append(source)
    path = [[float(axis[i]) for axis, i in zip(axes, point)] for point in reversed(turns)]
    timing["reconstruction"] = (perf_counter() - now) * 1000
    now = perf_counter()
    errors = validate_path(room_dims, obstacles, occupied_segments, pipe, path, clearance)
    timing["validation"] = (perf_counter() - now) * 1000
    if errors:
        return result("VALIDATION_FAILED", ", ".join(errors))
    return result("ROUTED", waypoints=path)


def route_all(scenario: dict, **options) -> dict:
    occupied = []
    routes = {}
    for pipe in scenario["pipes"]:
        key = pipe["id"]
        if key in routes:
            raise ValueError("Duplicate pipe ID")
        route = route_pipe_3d_astar(
            scenario["room_dims"], scenario["obstacles"], occupied, pipe, **options
        )
        routes[key] = route
        occupied.extend((a, b, pipe["radius"]) for a, b in pairwise(route["waypoints"]))
    return routes


def export_ifc4_model(scenario: dict, routes: dict, out_ifc_path: str) -> int:
    from engine.ifc import export_checked

    return export_checked(scenario, routes, out_ifc_path)
