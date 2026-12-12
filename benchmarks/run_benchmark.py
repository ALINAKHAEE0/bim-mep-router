"""One-factor-at-a-time trials. Raw repetitions are retained for review."""

import json
import platform
import tracemalloc
from pathlib import Path
from tempfile import TemporaryDirectory
from time import perf_counter

from engine.router import build_room_scenario, export_ifc4_model, route_all


def pipe(key, a, b):
    return dict(id=key, system=key, start=a, end=b, radius=0.05, initial_path=[a, b])


def crossing():
    a = pipe("A", [0.5, 2, 1.5], [5.5, 2, 1.5])
    b = pipe("B", [3, 2, 1.5], [3, 3.5, 1.5])
    return dict(room_dims=(6, 4, 3), obstacles=[], pipes=[a, b])


def scenario(count=2, width=0.5, systems=1, room=(6, 4, 3), end=5.5, wall=False):
    boxes = []
    for i in range(count):
        x = 3 + (i - (count - 1) / 2) * 0.75
        # Constant total raw box volume when count changes.
        boxes.append(
            dict(
                id=f"C{i}",
                type="IfcColumn",
                min=[x - 0.25 / count, 2 - width / 2, 0],
                max=[x + 0.25 / count, 2 + width / 2, 3],
            )
        )
    if wall:
        boxes.append(dict(id="Barrier", type="IfcWall", min=[2.92, 0, 0], max=[3.04, 4, 3]))
    pipes = [
        pipe(f"P{i}", [0.5, 2, z], [end, 2, z])
        for i, z in enumerate([1.5, 1.0, 2.0, 0.5][:systems])
    ]
    return dict(room_dims=room, obstacles=boxes, pipes=pipes)


def scenarios():
    yield "control", scenario(), {}
    yield "fine", scenario(), dict(step=0.125)
    yield "coarse", scenario(), dict(step=0.5)
    yield "count 5", scenario(count=5), {}
    yield "dense", scenario(width=2), {}
    yield "systems 4", scenario(systems=4), {}
    yield "volume 4x", scenario(room=(6, 8, 6)), {}
    yield "short", scenario(end=4.5), {}
    yield "no penalty", scenario(), dict(bend_weight=0.0)
    yield "sealed", scenario(wall=True), {}
    yield "A then B", crossing(), {}
    sc = crossing()
    sc["pipes"].reverse()
    yield "B then A", sc, {}
    yield "demo", build_room_scenario(), {}


def measure(sc, opts, dest):
    clock = perf_counter()
    routes = route_all(sc, **opts)
    mid = perf_counter()
    segments = export_ifc4_model(sc, routes, dest)
    end = perf_counter()
    rs = list(routes.values())
    valid = [r for r in rs if r["validated"]]
    return dict(
        solve_ms=(mid - clock) * 1000,
        ifc_with_check_ms=(end - mid) * 1000,
        segments=segments,
        stage_ms={k: sum(r["timings_ms"][k] for r in rs) for k in rs[0]["timings_ms"]},
        statuses=[r["status"] for r in rs],
        expanded=sum(r["nodes_expanded"] for r in rs),
        success=len(valid) / len(rs),
        validation_success=len(valid) / len(rs),
        validation_attempts=sum(r["status"] in ("ROUTED", "VALIDATION_FAILED") for r in rs),
        valid_only={
            k: sum(r[k] for r in valid) if valid else None
            for k in ("length_m", "num_bends", "cost_m")
        },
    )


def main():
    report = dict(platform=platform.platform(), python=platform.python_version(), cases={})
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "trial.ifc"
        measure(scenario(), {}, path)
        for label, sc, opts in scenarios():
            runs = [measure(sc, opts, path) for _ in range(3)]
            tracemalloc.start()
            route_all(sc, **opts)
            _, peak = tracemalloc.get_traced_memory()
            tracemalloc.stop()
            report["cases"][label] = dict(settings=opts, peak_traced_solve_bytes=peak, runs=runs)
            print(label, runs[0]["statuses"], flush=True)
    Path("evidence/scaling.json").write_text(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
