from engine.router import build_room_scenario, route_pipe_3d_astar

sc = build_room_scenario()
for start in ([0.61, 2.5, 2.25], [-1, 2.5, 2.25], [0.25, 2.5, 2.25], [9.5, 2.5, 2.25]):
    p = dict(sc["pipes"][0], start=start)
    print(start, route_pipe_3d_astar(sc["room_dims"], [], [], p, clearance=0.25))
