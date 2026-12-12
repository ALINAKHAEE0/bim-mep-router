import os, sys
import numpy as np
import plotly.graph_objects as go
import streamlit as st

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from engine.router import build_room_scenario, detect_clashes, route_pipe_3d_astar, export_ifc4_model

st.set_page_config(page_title="3D BIM MEP Router", layout="wide")
st.title("3D BIM MEP Router — Bend-Penalized 3D A* & IFC4 Export")
st.caption("Priority-ordered orthogonal MEP routing around structural obstacles with continuous segment-box collision validation.")

def _add_cylinder_mesh(fig, p1, p2, radius, color, name, showlegend=False):
    p1, p2 = np.array(p1, dtype=float), np.array(p2, dtype=float)
    vec = p2 - p1; length = float(np.linalg.norm(vec))
    if length < 1e-4: return
    z_axis = vec / length
    ref = np.array([0.0, 1.0, 0.0]) if abs(z_axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x_axis = np.cross(ref, z_axis); x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    n_sides = 14
    angles = np.linspace(0, 2 * np.pi, n_sides, endpoint=False)
    verts = np.array([base + radius * np.cos(a) * x_axis + radius * np.sin(a) * y_axis for base in (p1, p2) for a in angles])
    i_idx, j_idx, k_idx = [], [], []
    for k in range(n_sides):
        kn = (k + 1) % n_sides
        i_idx.extend([k, k]); j_idx.extend([kn, n_sides + kn]); k_idx.extend([n_sides + kn, n_sides + k])
    fig.add_trace(go.Mesh3d(x=verts[:, 0], y=verts[:, 1], z=verts[:, 2], i=i_idx, j=j_idx, k=k_idx, color=color, opacity=0.95, name=name, legendgroup=name, showlegend=showlegend, hoverinfo="name"))

with st.sidebar:
    st.header("1. Structural Layout")
    col_shift_x = st.slider("Shift Column C1 (X axis, m)", -1.5, 2.5, 0.0, 0.25)
    col_shift_y = st.slider("Shift Column C1 (Y axis, m)", -1.0, 1.5, 0.0, 0.25)
    st.header("2. Routing Cost & Clearance")
    clearance = st.slider("Safety Clearance Margin (m)", 0.05, 0.35, 0.12, 0.01)
    bend_weight = st.slider("90° Bend Penalty Weight (m-eq)", 0.0, 5.0, 1.5, 0.25)
    show_initial = st.checkbox("Show Initial Clashing Paths (Red Dashed)", value=True)

scenario = build_room_scenario(col_shift_x=col_shift_x, col_shift_y=col_shift_y)
initial_clashes = detect_clashes(scenario["obstacles"], scenario["pipes"], clearance=clearance, use_routed=False)

occupied_segments, routes = [], {}
for pipe in scenario["pipes"]:
    res = route_pipe_3d_astar(scenario["room_dims"], scenario["obstacles"], occupied_segments, pipe, clearance=clearance, bend_weight=bend_weight)
    routes[pipe["id"]] = res
    if res["status"] == "ROUTED":
        wps = res["waypoints"]
        for i in range(len(wps) - 1): occupied_segments.append((np.array(wps[i]), np.array(wps[i + 1]), pipe["radius"]))

post_clashes = detect_clashes(scenario["obstacles"], scenario["pipes"], clearance=clearance, use_routed=True, routes=routes)
os.makedirs("output", exist_ok=True)
out_ifc = "output/routed_mep_model.ifc"
exported_segs = export_ifc4_model(scenario, routes, out_ifc)

m1, m2, m3, m4 = st.columns(4)
m1.metric("Routed Systems", f"{sum(1 for r in routes.values() if r['status'] == 'ROUTED')} / {len(scenario['pipes'])}")
m2.metric("Initial -> Post-Route Clashes (Routed)", f"{len(initial_clashes)} -> {len(post_clashes)}")
m3.metric("Total 90° Bends", sum(r["num_bends"] for r in routes.values()))
m4.metric("Total A* Solve Time", f"{round(sum(r['solve_time_ms'] for r in routes.values()), 1)} ms")

fig = go.Figure()
fig.add_trace(go.Mesh3d(x=[0, 10, 10, 0], y=[0, 0, 8, 8], z=[0, 0, 0, 0], i=[0, 0], j=[1, 2], k=[2, 3], color="#cbd5e1", opacity=0.45, name="Floor Slab", hoverinfo="skip"))

for obs in scenario["obstacles"]:
    x0, y0, z0 = obs["min"]; x1, y1, z1 = obs["max"]
    color, opacity = ("#334155", 0.92) if obs["type"] == "IfcColumn" else (("#64748b", 0.35) if obs["type"] == "IfcBeam" else ("#d97706", 0.80))
    vx, vy, vz = [x0, x1, x1, x0, x0, x1, x1, x0], [y0, y0, y1, y1, y0, y0, y1, y1], [z0, z0, z0, z0, z1, z1, z1, z1]
    fig.add_trace(go.Mesh3d(x=vx, y=vy, z=vz, i=[7, 0, 0, 0, 4, 4, 6, 6, 4, 0, 3, 2], j=[3, 4, 1, 2, 5, 6, 5, 2, 0, 1, 6, 3], k=[0, 7, 2, 3, 6, 7, 1, 1, 5, 5, 7, 6], color=color, opacity=opacity, name=f"{obs['id']} ({obs['type']})", hoverinfo="name"))

palette = ["#0284c7", "#059669", "#7c3aed"]
for idx, pipe in enumerate(scenario["pipes"]):
    if show_initial:
        init_pts = np.array(pipe["initial_path"])
        fig.add_trace(go.Scatter3d(x=init_pts[:, 0], y=init_pts[:, 1], z=init_pts[:, 2], mode="lines", line=dict(color="#ef4444", width=4, dash="dash"), name=f"{pipe['id']} (Initial)"))
    res = routes[pipe["id"]]
    if res["status"] == "ROUTED" and res["waypoints"]:
        wps = res["waypoints"]
        lbl = f"{pipe['id']} (Routed: {res['length_m']}m, {res['num_bends']} bends)"
        for k in range(len(wps) - 1): _add_cylinder_mesh(fig, wps[k], wps[k + 1], pipe["radius"], palette[idx % len(palette)], lbl, showlegend=(k == 0))
        if len(wps) > 2:
            bends = np.array(wps[1:-1])
            fig.add_trace(go.Scatter3d(x=bends[:, 0], y=bends[:, 1], z=bends[:, 2], mode="markers", marker=dict(size=5, color="#0f172a"), showlegend=False))

fig.update_layout(scene=dict(xaxis=dict(title="X (m)", range=[0, 10]), yaxis=dict(title="Y (m)", range=[0, 8]), zaxis=dict(title="Z (m)", range=[0, 3.5]), aspectmode="data", camera=dict(eye=dict(x=1.45, y=-1.55, z=1.15))), height=640, margin=dict(l=0, r=0, t=10, b=0))
st.plotly_chart(fig, use_container_width=True)

col_tbl, col_dl = st.columns([3, 1])
with col_tbl:
    st.subheader("Routing & Validation Summary")
    st.dataframe([{"System": p["id"], "Status": routes[p["id"]]["status"], "Initial Length (m)": round(float(np.linalg.norm(np.array(p["end"]) - np.array(p["start"]))), 3), "Routed Length (m)": routes[p["id"]]["length_m"], "90° Bends": routes[p["id"]]["num_bends"], "Nodes Expanded": routes[p["id"]]["nodes_expanded"], "Solve Time (ms)": routes[p["id"]]["solve_time_ms"]} for p in scenario["pipes"]], use_container_width=True)
with col_dl:
    st.subheader("Export BIM Model")
    st.caption(f"Exported IFC4 Pipe Segments: {exported_segs}")
    with open(out_ifc, "rb") as f:
        st.download_button(label="Download Routed IFC4 (.ifc)", data=f.read(), file_name="routed_mep_model.ifc", mime="application/octet-stream", use_container_width=True)
