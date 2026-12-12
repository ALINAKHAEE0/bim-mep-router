"""Write a new simplified model, validate it on disk, then publish atomically."""

from itertools import pairwise
from pathlib import Path
from tempfile import TemporaryDirectory

import ifcopenshell
import ifcopenshell.api
import ifcopenshell.geom
import ifcopenshell.util.unit
import ifcopenshell.validate
import numpy as np

from engine.validation import validate_path, vector


def _write(scenario: dict, routes: dict, out_ifc_path: str) -> int:
    ifc = ifcopenshell.api.run("project.create_file", version="IFC4")
    project = ifcopenshell.api.run(
        "root.create_entity", ifc, ifc_class="IfcProject", name="BIM_MEP_Router"
    )
    project.UnitsInContext = ifc.create_entity(
        "IfcUnitAssignment",
        Units=[ifc.create_entity("IfcSIUnit", UnitType="LENGTHUNIT", Name="METRE")],
    )
    ctx = ifcopenshell.api.run("context.add_context", ifc, context_type="Model")
    body_ctx = ifcopenshell.api.run(
        "context.add_context",
        ifc,
        context_type="Model",
        context_identifier="Body",
        target_view="MODEL_VIEW",
        parent=ctx,
    )
    site = ifcopenshell.api.run("root.create_entity", ifc, ifc_class="IfcSite", name="Site")
    building = ifcopenshell.api.run(
        "root.create_entity", ifc, ifc_class="IfcBuilding", name="Plant_Room"
    )
    storey = ifcopenshell.api.run(
        "root.create_entity", ifc, ifc_class="IfcBuildingStorey", name="Level_01"
    )
    ifcopenshell.api.run("aggregate.assign_object", ifc, relating_object=project, products=[site])
    ifcopenshell.api.run("aggregate.assign_object", ifc, relating_object=site, products=[building])
    ifcopenshell.api.run(
        "aggregate.assign_object", ifc, relating_object=building, products=[storey]
    )

    for obs in scenario["obstacles"]:
        prod = ifcopenshell.api.run(
            "root.create_entity", ifc, ifc_class=obs["type"], name=obs["id"]
        )
        ifcopenshell.api.run(
            "spatial.assign_container", ifc, relating_structure=storey, products=[prod]
        )
        bmin, bmax = np.array(obs["min"]), np.array(obs["max"])
        dims, center = bmax - bmin, (bmin + bmax) / 2.0
        mat = np.eye(4)
        mat[:3, 3] = [center[0], center[1], bmin[2]]
        ifcopenshell.api.run("geometry.edit_object_placement", ifc, product=prod, matrix=mat)
        prof = ifc.create_entity(
            "IfcRectangleProfileDef", ProfileType="AREA", XDim=float(dims[0]), YDim=float(dims[1])
        )
        solid = ifc.create_entity(
            "IfcExtrudedAreaSolid",
            SweptArea=prof,
            ExtrudedDirection=ifc.create_entity("IfcDirection", DirectionRatios=(0.0, 0.0, 1.0)),
            Depth=float(dims[2]),
        )
        prod.Representation = ifc.create_entity(
            "IfcProductDefinitionShape",
            Representations=[
                ifc.create_entity(
                    "IfcShapeRepresentation",
                    ContextOfItems=body_ctx,
                    RepresentationIdentifier="Body",
                    RepresentationType="SweptSolid",
                    Items=[solid],
                )
            ],
        )

    exported_segments = 0
    for pipe in scenario["pipes"]:
        route_info = routes.get(pipe["id"], {})
        if route_info.get("status") != "ROUTED":
            continue
        wps = route_info["waypoints"]
        for idx in range(len(wps) - 1):
            p1, p2 = np.array(wps[idx]), np.array(wps[idx + 1])
            vec = p2 - p1
            length = float(np.linalg.norm(vec))
            if length <= 0:
                raise ValueError("Degenerate segment")
            z_axis = vec / length
            ref = np.array([0.0, 1.0, 0.0]) if abs(z_axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
            x_axis = np.cross(ref, z_axis)
            x_axis /= np.linalg.norm(x_axis)
            y_axis = np.cross(z_axis, x_axis)
            mat = np.eye(4)
            mat[:3, 0], mat[:3, 1], mat[:3, 2], mat[:3, 3] = x_axis, y_axis, z_axis, p1
            seg = ifcopenshell.api.run(
                "root.create_entity",
                ifc,
                ifc_class="IfcPipeSegment",
                name=f"{pipe['id']}_Seg{idx + 1}",
            )
            seg.Description = f"System={pipe.get('system', pipe['id'])}, clearance_m={route_info['clearance_m']}, sequence={idx + 1}"
            ifcopenshell.api.run(
                "spatial.assign_container", ifc, relating_structure=storey, products=[seg]
            )
            ifcopenshell.api.run("geometry.edit_object_placement", ifc, product=seg, matrix=mat)
            prof = ifc.create_entity(
                "IfcCircleProfileDef", ProfileType="AREA", Radius=float(pipe["radius"])
            )
            solid = ifc.create_entity(
                "IfcExtrudedAreaSolid",
                SweptArea=prof,
                ExtrudedDirection=ifc.create_entity(
                    "IfcDirection", DirectionRatios=(0.0, 0.0, 1.0)
                ),
                Depth=length,
            )
            seg.Representation = ifc.create_entity(
                "IfcProductDefinitionShape",
                Representations=[
                    ifc.create_entity(
                        "IfcShapeRepresentation",
                        ContextOfItems=body_ctx,
                        RepresentationIdentifier="Body",
                        RepresentationType="SweptSolid",
                        Items=[solid],
                    )
                ],
            )
            exported_segments += 1
    ifc.write(out_ifc_path)
    return exported_segments


def mesh_points(element):
    if not element.Representation:
        raise ValueError("Missing representation")
    settings = ifcopenshell.geom.settings()
    settings.set("use-world-coords", True)
    shape = ifcopenshell.geom.create_shape(settings, element)
    v = np.array(shape.geometry.verts).reshape(-1, 3)
    if not len(shape.geometry.faces) or not np.isfinite(v).all() or np.any(np.ptp(v, axis=0) <= 0):
        raise ValueError("Invalid geometry")
    return v


def verify_file(path, segments, obstacles):
    model = ifcopenshell.open(str(path))
    logger = ifcopenshell.validate.json_logger()
    ifcopenshell.validate.validate(model, logger, express_rules=True)
    if logger.statements:
        raise ValueError(str(logger.statements[:2]))
    if model.schema != "IFC4" or ifcopenshell.util.unit.calculate_unit_scale(model) != 1:
        raise ValueError("Expected IFC4 metres")
    boxes = {o["id"]: o for o in obstacles}
    elements = model.by_type("IfcElement")
    if len(elements) != len(segments) + len(boxes) or {e.Name for e in elements} != set(
        segments
    ) | set(boxes):
        raise ValueError("Unexpected element inventory")
    for el in elements:
        if len(el.ContainedInStructure) != 1 or not el.ContainedInStructure[
            0
        ].RelatingStructure.is_a("IfcBuildingStorey"):
            raise ValueError("Missing storey")
        v = mesh_points(el)
        if el.Name in boxes:
            o = boxes[el.Name]
            valid = el.is_a(o["type"]) and np.allclose(
                [v.min(0), v.max(0)], [o["min"], o["max"]], atol=1e-7, rtol=0
            )
        else:
            a, b, r = segments[el.Name]
            length = np.linalg.norm(b - a)
            axis = (b - a) / length
            axial = (v - a) @ axis
            radii = np.linalg.norm(v - a - np.outer(axial, axis), axis=1)
            valid = (
                el.is_a("IfcPipeSegment")
                and bool(el.Description)
                and np.allclose([axial.min(), axial.max()], [0, length], rtol=0, atol=1e-7)
                and np.allclose(radii, r, rtol=0, atol=1e-7)
            )
        if not valid:
            raise ValueError(f"Geometry mismatch for {el.Name}")


def export_checked(scenario, routes, out_ifc_path):
    segments = {}
    occupied = []
    seen = set()
    for p in scenario["pipes"]:
        key = p["id"]
        if key in seen:
            raise ValueError("Duplicate pipe ID")
        seen.add(key)
        route = routes.get(key, {})
        if route.get("status") != "ROUTED":
            continue
        if not route.get("validated") or "clearance_m" not in route:
            raise ValueError("Unverified route")
        path = route["waypoints"]
        errors = validate_path(
            scenario["room_dims"], scenario["obstacles"], occupied, p, path, route["clearance_m"]
        )
        if errors:
            raise ValueError(", ".join(errors))
        for i, (a, b) in enumerate(pairwise(path), 1):
            segment = (vector(a), vector(b), p["radius"])
            segments[f"{key}_Seg{i}"] = segment
            occupied.append(segment)
    out = Path(out_ifc_path)
    with TemporaryDirectory(dir=out.parent) as tmp:
        candidate = Path(tmp) / "model.ifc"
        count = _write(scenario, routes, str(candidate))
        verify_file(candidate, segments, scenario["obstacles"])
        candidate.replace(out)
    return count


def import_region(path, origin, size, types=("IfcBeam", "IfcColumn")):
    """Select world SI meshes intersecting a crop. Fail closed on unreadable products."""
    model = ifcopenshell.open(str(path))
    origin = vector(origin)
    size = vector(size)
    if np.any(size <= 0):
        raise ValueError("Invalid region")
    boxes = []
    considered = 0
    for kind in types:
        for el in model.by_type(kind):
            considered += 1
            v = mesh_points(el) - origin
            lo, hi = v.min(0), v.max(0)
            if np.all(hi >= 0) and np.all(lo <= size):
                boxes.append(dict(id=el.GlobalId, type=kind, min=lo.tolist(), max=hi.tolist()))
    return dict(
        room_dims=size.tolist(),
        obstacles=boxes,
        pipes=[],
        origin=origin.tolist(),
        schema=model.schema,
        considered=considered,
    )
