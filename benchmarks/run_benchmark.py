import os
import sys
import numpy as np

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from engine.router import build_room_scenario, route_pipe_3d_astar


def run_scalability_benchmark():
    configs = [
        {"label": "Baseline (10x8x3.5m, step=0.25m)", "scale": (1.0, 1.0, 1.0), "step": 0.25},
        {"label": "Larger Zone (15x12x4.0m, step=0.25m)", "scale": (1.5, 1.5, 1.14), "step": 0.25},
        {"label": "Finest Grid (10x8x3.5m, step=0.20m)", "scale": (1.0, 1.0, 1.0), "step": 0.20},
    ]

    print(f"{'Scenario':<38} | {'Routed':<7} | {'Nodes':<8} | {'Time (ms)':<10}")
    print("-" * 76)

    for cfg in configs:
        base = build_room_scenario()
        sx, sy, sz = cfg["scale"]
        room_dims = (base["room_dims"][0] * sx, base["room_dims"][1] * sy, base["room_dims"][2] * sz)

        scaled_obs = []
        for obs in base["obstacles"]:
            scaled_obs.append({
                "id": obs["id"],
                "type": obs["type"],
                "min": [obs["min"][0] * sx, obs["min"][1] * sy, obs["min"][2] * sz],
                "max": [obs["max"][0] * sx, obs["max"][1] * sy, obs["max"][2] * sz],
            })

        scaled_pipes = []
        for p in base["pipes"]:
            np_pipe = dict(p)
            np_pipe["start"] = [p["start"][0] * sx, p["start"][1] * sy, p["start"][2] * sz]
            np_pipe["end"] = [p["end"][0] * sx, p["end"][1] * sy, p["end"][2] * sz]
            scaled_pipes.append(np_pipe)

        occupied = []
        total_nodes = 0
        total_ms = 0.0
        ok_count = 0

        for p in scaled_pipes:
            res = route_pipe_3d_astar(room_dims, scaled_obs, occupied, p, step=cfg["step"])
            total_nodes += res["nodes_expanded"]
            total_ms += res["solve_time_ms"]
            if res["status"] == "ROUTED":
                ok_count += 1
                wps = res["waypoints"]
                for i in range(len(wps) - 1):
                    occupied.append((np.array(wps[i]), np.array(wps[i + 1]), p["radius"]))

        print(f"{cfg['label']:<38} | {ok_count}/{len(scaled_pipes):<5} | {total_nodes:<8} | {total_ms:<10.1f}")


if __name__ == "__main__":
    run_scalability_benchmark()
