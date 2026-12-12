import json
import time

from engine.router import build_room_scenario, route_pipe_3d_astar

rows = []
for i in range(4):
    sc = build_room_scenario()
    occupied = []
    routes = []
    start = time.perf_counter()
    for p in sc["pipes"]:
        r = route_pipe_3d_astar(sc["room_dims"], sc["obstacles"], occupied, p)
        wp = r["waypoints"]
        occupied.extend((a, b, p["radius"]) for a, b in zip(wp, wp[1:]))
        routes.append([r[x] for x in ("status", "length_m", "num_bends", "nodes_expanded")])
    if i:
        rows.append(dict(routes=routes, wall_ms=round((time.perf_counter() - start) * 1000, 3)))
print(json.dumps(rows, indent=2))
