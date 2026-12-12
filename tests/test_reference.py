"""Small independent lattice oracle. A forbidden cell is a tiny centred cube."""

from heapq import heappop, heappush
from itertools import pairwise, product

import ifcopenshell as ios
import ifcopenshell.geom
import numpy as np
import pytest

from benchmarks.run_benchmark import crossing, pipe
from engine.ifc import import_region, verify_file
from engine.router import export_ifc4_model, route_all, route_pipe_3d_astar
from engine.validation import validate_path

A = (1, 2, 1)
B = (4, 2, 2)
ROOM = (5, 5, 3)


def oracle(blocks, weight):
    cells = set(product(range(1, 5), range(1, 5), [1, 2])) - set(blocks)
    # Construct explicit adjacency from all cell pairs. No router helpers.
    adj = {p: [q for q in cells if sum((a - b) ** 2 for a, b in zip(p, q)) == 1] for p in cells}
    queue = [(0, A, (0, 0, 0))]
    visited = set()
    while queue:
        cost, p, d = heappop(queue)
        if (p, d) in visited:
            continue
        visited.add((p, d))
        if p == B:
            return cost
        for q in adj[p]:
            move = tuple(b - a for a, b in zip(p, q))
            penalty = weight if any(d) and d != move else 0
            heappush(queue, (cost + 1 + penalty, q, move))
    return None


@pytest.mark.parametrize("w", [0, 0.75, 3.0])
@pytest.mark.parametrize(
    "blocks",
    [[], [(2, 2, 1)], [(2, 2, 1), (3, 2, 2)], [(2, y, z) for y in range(1, 5) for z in [1, 2]]],
)
def test_reference(blocks, w):
    boxes = [dict(min=np.array(p) - 0.1, max=np.array(p) + 0.1) for p in blocks]
    result = route_pipe_3d_astar(ROOM, boxes, [], pipe("A", A, B), step=1.0, bend_weight=w)
    expected = oracle(blocks, w)
    if expected is None:
        assert result["status"] == "NO_PATH"
    else:
        path = result["waypoints"]
        assert result["validated"] and result["cost_m"] == expected
        assert tuple(path[0]) == A and tuple(path[-1]) == B
        assert all(np.count_nonzero(np.subtract(b, a)) == 1 for a, b in pairwise(path))
        assert result["num_bends"] == len(path) - 2


def test_edge_between_clear_nodes():
    # 0.02 + 2*(0.05+0.01) = 0.14 m in the middle of a 1 m edge.
    box = dict(min=[2.49, 0, 0], max=[2.51, 5, 3])
    p = pipe("A", A, (4, 2, 1))
    result = route_pipe_3d_astar(ROOM, [box], [], p, step=1, clearance=0.01)
    assert result["status"] == "NO_PATH"
    box.update(min=[2.49, 1.9, 0], max=[2.51, 2.1, 3])
    result = route_pipe_3d_astar(ROOM, [box], [], p, step=1, clearance=0.01)
    assert result["validated"] and result["length_m"] == 5
    for a, b in pairwise(result["waypoints"]):
        if min(a[0], b[0]) < 2.5 < max(a[0], b[0]):
            assert abs(a[1] - 2) >= 1


@pytest.mark.parametrize(
    "a,status",
    [
        ((-1, 2, 1), "OUT_OF_BOUNDS"),
        ((0.61, 2, 1), "OFF_GRID"),
        (B, "IDENTICAL_ENDPOINTS"),
        ((0.1, 2, 1), "BOUNDARY_CLEARANCE"),
        ((1, 2, 2.9), "BOUNDARY_CLEARANCE"),
        ((1, 2, 0.1), "BOUNDARY_CLEARANCE"),
        ((np.nan, 2, 1), "INVALID_INPUT"),
    ],
)
def test_endpoints(a, status):
    r = route_pipe_3d_astar(ROOM, [], [], pipe("A", a, B), step=0.1)
    assert r["status"] == status and not r["waypoints"] and r["cost_m"] is None


@pytest.mark.parametrize(
    "kw",
    [dict(step=0), dict(step=-1), dict(bend_weight=-0.1), dict(clearance=-1), dict(step=np.inf)],
)
def test_bad_options(kw):
    assert route_pipe_3d_astar(ROOM, [], [], pipe("A", A, B), **kw)["status"] == "INVALID_INPUT"


def test_bad_dimensions_and_budget():
    p = pipe("A", A, B)
    for room, boxes, rad in [
        ((0, 1, 1), [], 0.05),
        (ROOM, [dict(min=A, max=A)], 0.05),
        (ROOM, [], 0),
    ]:
        assert (
            route_pipe_3d_astar(room, boxes, [], dict(p, radius=rad))["status"] == "INVALID_INPUT"
        )
    assert route_pipe_3d_astar(ROOM, [], [], p, step=0.001)["status"] == "GRID_TOO_LARGE"


def test_order_and_pipe_clearance():
    sc = crossing()
    assert route_all(sc)["B"]["status"] == "BLOCKED_ENDPOINT"
    sc["pipes"].reverse()
    routes = route_all(sc)
    assert all(r["validated"] for r in routes.values())
    assert routes["A"]["length_m"] > 5
    assert "pipe clearance" in validate_path(
        sc["room_dims"],
        [],
        [([3, 2, 1.5], [3, 3.5, 1.5], 0.05)],
        sc["pipes"][1],
        sc["pipes"][1]["initial_path"],
        0.12,
    )


def test_reject_bad_segments():
    for path in [[A, A, B], [A, B], [A, (3, 2, 1), (2, 2, 1), (2, 2, 2), B], [A, (4, 2, 1)]]:
        assert validate_path(ROOM, [], [], pipe("A", A, B), path, 0.1)


def test_export_negative_axis_and_tamper(tmp_path):
    p = pipe("P", (4, 2, 1), A)
    sc = dict(room_dims=ROOM, pipes=[p], obstacles=[])
    routes = route_all(sc)
    path = tmp_path / "negative.ifc"
    assert export_ifc4_model(sc, routes, path) == 1
    model = ios.open(str(path))
    el = model.by_type("IfcPipeSegment")[0]
    settings = ios.geom.settings()
    settings.set("use-world-coords", True)
    shape = ios.geom.create_shape(settings, el)
    v = np.array(shape.geometry.verts).reshape(-1, 3)
    assert sorted(set(v[:, 0].round(6))) == [1.0, 4.0]
    assert np.allclose(np.hypot(v[:, 1] - 2, v[:, 2] - 1), 0.05)
    with pytest.raises(ValueError, match="Geometry mismatch"):
        verify_file(path, {"P_Seg1": (np.array([4, 2, 1]), np.array(A), 0.08)}, [])
    routes["P"]["waypoints"][0][0] = 3
    with pytest.raises(ValueError, match="endpoint"):
        export_ifc4_model(sc, routes, tmp_path / "bad.ifc")
    assert not (tmp_path / "bad.ifc").exists()


def test_import_crop_and_partial_export(tmp_path):
    sc = crossing()
    sc["obstacles"] = [dict(id="Col", type="IfcColumn", min=[1, 1, 0], max=[1.5, 1.3, 3])]
    path = tmp_path / "partial.ifc"
    assert export_ifc4_model(sc, route_all(sc), path) == 1
    assert ios.open(str(path)).by_type("IfcPipeSegment")[0].Name == "A_Seg1"
    cropped = import_region(path, [1, 1, 0], (3, 3, 3))
    assert np.allclose(cropped["obstacles"][0]["max"], [0.5, 0.3, 3])


def test_decimal_wall_tangency_and_exact_endpoints():
    p = pipe("T", [0.3, 1, 1], [2.7, 1, 1])
    p["radius"] = 0.1
    r = route_pipe_3d_astar((3, 3, 3), [], [], p, clearance=0.2, step=0.1)
    assert r["status"] == "ROUTED"
    assert r["waypoints"] == [p["start"], p["end"]]
    assert r["length_m"] == pytest.approx(2.4)
    assert r["num_bends"] == 0
    assert (
        route_pipe_3d_astar((3, 3, 3), [], [], p, clearance=0.200001, step=0.1)["status"]
        == "BOUNDARY_CLEARANCE"
    )
