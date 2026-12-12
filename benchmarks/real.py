"""One local beam avoidance task on the RWTH Restage demonstration model."""

import json
import sys

from engine.ifc import import_region
from engine.router import detect_clashes, route_all


def run(path):
    sc = import_region(path, [0.5, -2.25, 1.4], [6, 2, 2])
    a, b = [1, 0.25, 1], [1, 1.375, 1]
    sc["pipes"] = [dict(id="Trial", radius=0.04, start=a, end=b, initial_path=[a, b])]
    clashes = detect_clashes(sc["obstacles"], sc["pipes"], clearance=0.06)
    routes = route_all(sc, clearance=0.06, step=0.125)
    return dict(
        schema=sc["schema"],
        origin=sc["origin"],
        region=sc["room_dims"],
        considered=sc["considered"],
        selected=len(sc["obstacles"]),
        initial_clashes=len(clashes),
        routes=routes,
    )


if __name__ == "__main__":
    print(json.dumps(run(sys.argv[1]), indent=2, allow_nan=False))
