import os
import sys
import numpy as np
import ifcopenshell

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from engine.router import build_room_scenario, detect_clashes, route_pipe_3d_astar, export_ifc4_model


def test_thin_obstacle_no_tunneling():
    """مسیریابی باید مانع باریک بین دو نقطه گرید را دور بزند و از داخل آن عبور نکند."""
    room_dims = (6.0, 4.0, 3.0)
    thin_fin = [{"id": "Thin_Fin", "type": "IfcMember", "min": [2.10, 1.5, 1.0], "max": [2.15, 2.5, 2.0]}]
    pipe = {
        "id": "Pipe_Test_01",
        "system": "Test",
        "radius": 0.05,
        "start": [1.0, 2.0, 1.5],
        "end": [3.0, 2.0, 1.5],
        "initial_path": [[1.0, 2.0, 1.5], [3.0, 2.0, 1.5]],
    }
    res = route_pipe_3d_astar(room_dims, thin_fin, [], pipe, clearance=0.10, bend_weight=1.0, step=0.25)
    assert res["status"] == "ROUTED"
    clashes = detect_clashes(thin_fin, [pipe], clearance=0.10, use_routed=True, routes={"Pipe_Test_01": res})
    assert len(clashes) == 0


def test_bend_penalty_reduces_or_matches_bends():
    """جریمه بیشتر زانو نباید تعداد زانو را نسبت به حالت بدون جریمه بیشتر کند."""
    sc = build_room_scenario()
    pipe = sc["pipes"][0]
    low_pen = route_pipe_3d_astar(sc["room_dims"], sc["obstacles"], [], pipe, clearance=0.12, bend_weight=0.0, step=0.25)
    high_pen = route_pipe_3d_astar(sc["room_dims"], sc["obstacles"], [], pipe, clearance=0.12, bend_weight=4.0, step=0.25)
    assert low_pen["status"] == "ROUTED" and high_pen["status"] == "ROUTED"
    assert high_pen["num_bends"] <= low_pen["num_bends"]


def test_no_path_and_ifc_excludes_failed_route(tmp_path):
    """مسیر محاصره‌شده باید BLOCKED_ENDPOINT بدهد و وارد IfcPipeSegment نشود."""
    room_dims = (4.0, 4.0, 3.0)
    box_cage = [
        {"id": "W1", "type": "IfcWall", "min": [0.75, 0.75, 0.5], "max": [1.25, 1.25, 2.5]},
    ]
    blocked_pipe = {
        "id": "Pipe_Trapped",
        "system": "Trapped",
        "radius": 0.05,
        "start": [1.0, 1.0, 1.5],
        "end": [3.0, 3.0, 1.5],
        "initial_path": [[1.0, 1.0, 1.5], [3.0, 3.0, 1.5]],
    }
    res = route_pipe_3d_astar(room_dims, box_cage, [], blocked_pipe, clearance=0.10, bend_weight=1.0, step=0.25)
    assert res["status"] == "BLOCKED_ENDPOINT"

    out_ifc = tmp_path / "test_out.ifc"
    segs = export_ifc4_model({"obstacles": box_cage, "pipes": [blocked_pipe]}, {"Pipe_Trapped": res}, str(out_ifc))
    assert segs == 0
    model = ifcopenshell.open(str(out_ifc))
    assert len(model.by_type("IfcPipeSegment")) == 0


def test_ifc4_export_valid_segments(tmp_path):
    """مسیرهای موفق باید به صورت IfcPipeSegment معتبر در IFC4 ذخیره شوند."""
    sc = build_room_scenario()
    occupied = []
    routes = {}
    for p in sc["pipes"]:
        r = route_pipe_3d_astar(sc["room_dims"], sc["obstacles"], occupied, p)
        routes[p["id"]] = r
        if r["status"] == "ROUTED":
            wps = r["waypoints"]
            for i in range(len(wps) - 1):
                occupied.append((np.array(wps[i]), np.array(wps[i + 1]), p["radius"]))

    out_ifc = tmp_path / "routed_valid.ifc"
    n_segs = export_ifc4_model(sc, routes, str(out_ifc))
    assert n_segs > 0
    assert os.path.exists(out_ifc)
    model = ifcopenshell.open(str(out_ifc))
    assert len(model.by_type("IfcPipeSegment")) == n_segs
