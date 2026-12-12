import time
import heapq
import numpy as np
import ifcopenshell
import ifcopenshell.api

def build_room_scenario(col_shift_x: float = 0.0, col_shift_y: float = 0.0, pipe_radius: float = 0.075):
    room_dims = (10.0, 8.0, 3.5)
    obstacles = [
        {"id": "Col_C1", "type": "IfcColumn", "min": [2.75 + col_shift_x, 2.25 + col_shift_y, 0.0], "max": [3.25 + col_shift_x, 2.75 + col_shift_y, 3.5]},
        {"id": "Col_C2", "type": "IfcColumn", "min": [6.50, 2.25, 0.0], "max": [7.00, 2.75, 3.5]},
        {"id": "Col_C3", "type": "IfcColumn", "min": [2.75, 5.25, 0.0], "max": [3.25, 5.75, 3.5]},
        {"id": "Col_C4", "type": "IfcColumn", "min": [6.50, 5.25, 0.0], "max": [7.00, 5.75, 3.5]},
        {"id": "Beam_North", "type": "IfcBeam", "min": [0.0, 2.35, 3.00], "max": [10.0, 2.65, 3.5]},
        {"id": "Beam_South", "type": "IfcBeam", "min": [0.0, 5.35, 3.00], "max": [10.0, 5.65, 3.5]},
        {"id": "Thin_Web_Plate", "type": "IfcMember", "min": [4.85, 2.10, 1.80], "max": [4.92, 2.90, 2.80]},
    ]
    pipes = [
        {"id": "Pipe_ChilledWater_01", "system": "Chilled Water (Priority 1)", "radius": pipe_radius, "start": [0.50, 2.50, 2.25], "end": [9.50, 2.50, 2.25], "initial_path": [[0.50, 2.50, 2.25], [9.50, 2.50, 2.25]]},
        {"id": "Pipe_Sprinkler_02", "system": "Fire Sprinkler (Priority 2)", "radius": round(pipe_radius * 0.8, 3), "start": [3.00, 0.50, 2.50], "end": [3.00, 7.50, 2.50], "initial_path": [[3.00, 0.50, 2.50], [3.00, 7.50, 2.50]]},
        {"id": "Duct_SupplyAir_03", "system": "Ventilation Duct (Priority 3)", "radius": round(pipe_radius * 1.2, 3), "start": [0.50, 5.50, 2.00], "end": [9.50, 5.50, 2.00], "initial_path": [[0.50, 5.50, 2.00], [9.50, 5.50, 2.00]]},
    ]
    return {"room_dims": room_dims, "obstacles": obstacles, "pipes": pipes}

def _ortho_segment_hits_box(p1, p2, bmin, bmax, margin: float) -> bool:
    smin, smax = np.minimum(p1, p2), np.maximum(p1, p2)
    return bool(np.all(smax >= np.array(bmin) - margin) and np.all(smin <= np.array(bmax) + margin))

def _segment_is_collision_free(p1, p2, obstacles: list, occupied_segments: list, pipe_radius: float, clearance: float) -> bool:
    for obs in obstacles:
        if _ortho_segment_hits_box(p1, p2, obs["min"], obs["max"], clearance + pipe_radius):
            return False
    for seg_p1, seg_p2, other_r in occupied_segments:
        if _ortho_segment_hits_box(p1, p2, np.minimum(seg_p1, seg_p2), np.maximum(seg_p1, seg_p2), clearance + pipe_radius + other_r):
            return False
    return True

def detect_clashes(obstacles: list, pipes: list, clearance: float = 0.12, use_routed: bool = False, routes: dict = None) -> list:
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
                if _ortho_segment_hits_box(path[i], path[i + 1], obs["min"], obs["max"], clearance + pipe["radius"]):
                    clashes.append({"pipe_id": pipe["id"], "obstacle_id": obs["id"], "obstacle_type": obs["type"]})
    return clashes

def route_pipe_3d_astar(room_dims, obstacles, occupied_segments, pipe, clearance: float = 0.12, bend_weight: float = 1.5, step: float = 0.25) -> dict:
    t0 = time.perf_counter()
    nx, ny, nz = int(round(room_dims[0] / step)) + 1, int(round(room_dims[1] / step)) + 1, int(round(room_dims[2] / step)) + 1
    margin = clearance + pipe["radius"]
    to_idx = lambda pt: (int(np.clip(round(pt[0] / step), 1, nx - 2)), int(np.clip(round(pt[1] / step), 1, ny - 2)), int(np.clip(round(pt[2] / step), 1, nz - 2)))
    to_world = lambda idx: [round(idx[0] * step, 3), round(idx[1] * step, 3), round(idx[2] * step, 3)]
    s_idx, e_idx = to_idx(pipe["start"]), to_idx(pipe["end"])
    s_world, e_world = to_world(s_idx), to_world(e_idx)

    blocked = np.zeros((nx, ny, nz), dtype=bool)
    gx, gy, gz = np.meshgrid(np.arange(nx) * step, np.arange(ny) * step, np.arange(nz) * step, indexing="ij")
    for obs in obstacles:
        blocked |= (gx >= obs["min"][0] - margin) & (gx <= obs["max"][0] + margin) & (gy >= obs["min"][1] - margin) & (gy <= obs["max"][1] + margin) & (gz >= obs["min"][2] - margin) & (gz <= obs["max"][2] + margin)
    for seg_p1, seg_p2, other_r in occupied_segments:
        om = clearance + pipe["radius"] + other_r
        smin, smax = np.minimum(seg_p1, seg_p2) - om, np.maximum(seg_p1, seg_p2) + om
        blocked |= (gx >= smin[0]) & (gx <= smax[0]) & (gy >= smin[1]) & (gy <= smax[1]) & (gz >= smin[2]) & (gz <= smax[2])

    if blocked[s_idx] or blocked[e_idx]:
        return {"status": "BLOCKED_ENDPOINT", "waypoints": [], "length_m": 0.0, "num_bends": 0, "nodes_expanded": 0, "solve_time_ms": round((time.perf_counter() - t0) * 1000.0, 2)}

    dirs = [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
    pq = [(0.0, 0.0, s_idx, None)]
    best_g, parent, goal_state, nodes_expanded = {(s_idx, None): 0.0}, {}, None, 0

    while pq:
        f, g, curr, prev_dir = heapq.heappop(pq)
        if g > best_g.get((curr, prev_dir), 1e18): continue
        nodes_expanded += 1
        if curr == e_idx:
            goal_state = (curr, prev_dir); break
        curr_w = to_world(curr)
        for d in dirs:
            nxt = (curr[0] + d[0], curr[1] + d[1], curr[2] + d[2])
            if not (1 <= nxt[0] < nx - 1 and 1 <= nxt[1] < ny - 1 and 1 <= nxt[2] < nz - 1) or blocked[nxt]: continue
            if not _segment_is_collision_free(curr_w, to_world(nxt), obstacles, occupied_segments, pipe["radius"], clearance): continue
            ng = g + 1.0 + ((bend_weight / step) if (prev_dir is not None and d != prev_dir) else 0.0)
            if ng < best_g.get((nxt, d), 1e18):
                best_g[(nxt, d)], parent[(nxt, d)] = ng, (curr, prev_dir)
                heapq.heappush(pq, (ng + abs(nxt[0] - e_idx[0]) + abs(nxt[1] - e_idx[1]) + abs(nxt[2] - e_idx[2]), ng, nxt, d))

    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
    if goal_state is None:
        return {"status": "NO_PATH", "waypoints": [], "length_m": 0.0, "num_bends": 0, "nodes_expanded": nodes_expanded, "solve_time_ms": elapsed_ms}

    grid_cells, st = [], goal_state
    while st in parent:
        grid_cells.append(st[0]); st = parent[st]
    grid_cells.append(s_idx); grid_cells.reverse()

    waypoints = [s_world]
    for k in range(1, len(grid_cells) - 1):
        d1 = tuple(grid_cells[k][i] - grid_cells[k - 1][i] for i in range(3))
        d2 = tuple(grid_cells[k + 1][i] - grid_cells[k][i] for i in range(3))
        if d1 != d2: waypoints.append(to_world(grid_cells[k]))
    waypoints.append(e_world)

    for k in range(len(waypoints) - 1):
        if not _segment_is_collision_free(waypoints[k], waypoints[k + 1], obstacles, occupied_segments, pipe["radius"], clearance):
            return {"status": "VALIDATION_FAILED", "waypoints": [], "length_m": 0.0, "num_bends": 0, "nodes_expanded": nodes_expanded, "solve_time_ms": elapsed_ms}

    total_len = sum(float(np.linalg.norm(np.array(waypoints[k + 1]) - np.array(waypoints[k]))) for k in range(len(waypoints) - 1))
    return {"status": "ROUTED", "waypoints": waypoints, "length_m": round(total_len, 3), "num_bends": max(0, len(waypoints) - 2), "nodes_expanded": nodes_expanded, "solve_time_ms": elapsed_ms}

def export_ifc4_model(scenario: dict, routes: dict, out_ifc_path: str) -> int:
    ifc = ifcopenshell.api.run("project.create_file", version="IFC4")
    project = ifcopenshell.api.run("root.create_entity", ifc, ifc_class="IfcProject", name="BIM_MEP_Router")
    project.UnitsInContext = ifc.create_entity("IfcUnitAssignment", Units=[ifc.create_entity("IfcSIUnit", UnitType="LENGTHUNIT", Name="METRE")])
    ctx = ifcopenshell.api.run("context.add_context", ifc, context_type="Model")
    body_ctx = ifcopenshell.api.run("context.add_context", ifc, context_type="Model", context_identifier="Body", target_view="MODEL_VIEW", parent=ctx)
    site = ifcopenshell.api.run("root.create_entity", ifc, ifc_class="IfcSite", name="Site")
    building = ifcopenshell.api.run("root.create_entity", ifc, ifc_class="IfcBuilding", name="Plant_Room")
    storey = ifcopenshell.api.run("root.create_entity", ifc, ifc_class="IfcBuildingStorey", name="Level_01")
    ifcopenshell.api.run("aggregate.assign_object", ifc, relating_object=project, products=[site])
    ifcopenshell.api.run("aggregate.assign_object", ifc, relating_object=site, products=[building])
    ifcopenshell.api.run("aggregate.assign_object", ifc, relating_object=building, products=[storey])

    for obs in scenario["obstacles"]:
        prod = ifcopenshell.api.run("root.create_entity", ifc, ifc_class=obs["type"], name=obs["id"])
        ifcopenshell.api.run("spatial.assign_container", ifc, relating_structure=storey, products=[prod])
        bmin, bmax = np.array(obs["min"]), np.array(obs["max"])
        dims, center = bmax - bmin, (bmin + bmax) / 2.0
        mat = np.eye(4); mat[:3, 3] = [center[0], center[1], bmin[2]]
        ifcopenshell.api.run("geometry.edit_object_placement", ifc, product=prod, matrix=mat)
        prof = ifc.create_entity("IfcRectangleProfileDef", ProfileType="AREA", XDim=float(dims[0]), YDim=float(dims[1]))
        solid = ifc.create_entity("IfcExtrudedAreaSolid", SweptArea=prof, ExtrudedDirection=ifc.create_entity("IfcDirection", DirectionRatios=(0.0, 0.0, 1.0)), Depth=float(dims[2]))
        prod.Representation = ifc.create_entity("IfcProductDefinitionShape", Representations=[ifc.create_entity("IfcShapeRepresentation", ContextOfItems=body_ctx, RepresentationIdentifier="Body", RepresentationType="SweptSolid", Items=[solid])])

    exported_segments = 0
    for pipe in scenario["pipes"]:
        route_info = routes.get(pipe["id"], {})
        if route_info.get("status") != "ROUTED": continue
        wps = route_info["waypoints"]
        for idx in range(len(wps) - 1):
            p1, p2 = np.array(wps[idx]), np.array(wps[idx + 1])
            vec = p2 - p1; length = float(np.linalg.norm(vec))
            if length < 1e-4: continue
            z_axis = vec / length
            ref = np.array([0.0, 1.0, 0.0]) if abs(z_axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
            x_axis = np.cross(ref, z_axis); x_axis /= np.linalg.norm(x_axis)
            y_axis = np.cross(z_axis, x_axis)
            mat = np.eye(4); mat[:3, 0], mat[:3, 1], mat[:3, 2], mat[:3, 3] = x_axis, y_axis, z_axis, p1
            seg = ifcopenshell.api.run("root.create_entity", ifc, ifc_class="IfcPipeSegment", name=f"{pipe['id']}_Seg{idx+1}")
            ifcopenshell.api.run("spatial.assign_container", ifc, relating_structure=storey, products=[seg])
            ifcopenshell.api.run("geometry.edit_object_placement", ifc, product=seg, matrix=mat)
            prof = ifc.create_entity("IfcCircleProfileDef", ProfileType="AREA", Radius=float(pipe["radius"]))
            solid = ifc.create_entity("IfcExtrudedAreaSolid", SweptArea=prof, ExtrudedDirection=ifc.create_entity("IfcDirection", DirectionRatios=(0.0, 0.0, 1.0)), Depth=length)
            seg.Representation = ifc.create_entity("IfcProductDefinitionShape", Representations=[ifc.create_entity("IfcShapeRepresentation", ContextOfItems=body_ctx, RepresentationIdentifier="Body", RepresentationType="SweptSolid", Items=[solid])])
            exported_segments += 1
    ifc.write(out_ifc_path)
    return exported_segments
