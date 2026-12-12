"""Interactive inspection of priority routing and verified IFC output."""

from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import plotly.graph_objects as go
import streamlit as st

from engine.router import build_room_scenario, detect_clashes, export_ifc4_model, route_all


def _add_cylinder_mesh(fig, p1, p2, radius, color, name, showlegend=False):
    p1, p2 = np.array(p1, dtype=float), np.array(p2, dtype=float)
    vec = p2 - p1
    length = float(np.linalg.norm(vec))
    if length < 1e-4:
        return
    z_axis = vec / length
    ref = np.array([0.0, 1.0, 0.0]) if abs(z_axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x_axis = np.cross(ref, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    n_sides = 14
    angles = np.linspace(0, 2 * np.pi, n_sides, endpoint=False)
    verts = np.array(
        [
            base + radius * np.cos(a) * x_axis + radius * np.sin(a) * y_axis
            for base in (p1, p2)
            for a in angles
        ]
    )
    i_idx, j_idx, k_idx = [], [], []
    for k in range(n_sides):
        kn = (k + 1) % n_sides
        i_idx.extend([k, k])
        j_idx.extend([kn, n_sides + kn])
        k_idx.extend([n_sides + kn, n_sides + k])
    fig.add_trace(
        go.Mesh3d(
            x=verts[:, 0],
            y=verts[:, 1],
            z=verts[:, 2],
            i=i_idx,
            j=j_idx,
            k=k_idx,
            color=color,
            opacity=0.95,
            name=name,
            legendgroup=name,
            showlegend=showlegend,
            hoverinfo="name",
        )
    )


def scene(scenario, routes, show_initial):
    fig = go.Figure()
    fig.add_trace(
        go.Mesh3d(
            x=[0, 10, 10, 0],
            y=[0, 0, 8, 8],
            z=[0, 0, 0, 0],
            i=[0, 0],
            j=[1, 2],
            k=[2, 3],
            color="#cbd5e1",
            opacity=0.45,
            name="Floor Slab",
            hoverinfo="skip",
        )
    )

    for obs in scenario["obstacles"]:
        x0, y0, z0 = obs["min"]
        x1, y1, z1 = obs["max"]
        color, opacity = (
            ("#334155", 0.92)
            if obs["type"] == "IfcColumn"
            else (("#64748b", 0.22) if obs["type"] == "IfcBeam" else ("#d97706", 0.80))
        )
        vx, vy, vz = (
            [x0, x1, x1, x0, x0, x1, x1, x0],
            [y0, y0, y1, y1, y0, y0, y1, y1],
            [z0, z0, z0, z0, z1, z1, z1, z1],
        )
        fig.add_trace(
            go.Mesh3d(
                x=vx,
                y=vy,
                z=vz,
                i=[7, 0, 0, 0, 4, 4, 6, 6, 4, 0, 3, 2],
                j=[3, 4, 1, 2, 5, 6, 5, 2, 0, 1, 6, 3],
                k=[0, 7, 2, 3, 6, 7, 1, 1, 5, 5, 7, 6],
                color=color,
                opacity=opacity,
                name=f"{obs['id']} ({obs['type']})",
                hoverinfo="name",
            )
        )

    palette = ["#0075BF", "#00826D", "#7040C0"]
    for idx, pipe in enumerate(scenario["pipes"]):
        if show_initial:
            init_pts = np.array(pipe["initial_path"])
            fig.add_trace(
                go.Scatter3d(
                    x=init_pts[:, 0],
                    y=init_pts[:, 1],
                    z=init_pts[:, 2],
                    mode="lines",
                    line=dict(color="#ef4444", width=4, dash="dash"),
                    name=f"{pipe['id']} (Initial)",
                )
            )
        res = routes[pipe["id"]]
        if res["status"] == "ROUTED" and res["waypoints"]:
            wps = res["waypoints"]
            lbl = f"{pipe['id']} (Routed: {res['length_m']}m, {res['num_bends']} bends)"
            for k in range(len(wps) - 1):
                _add_cylinder_mesh(
                    fig,
                    wps[k],
                    wps[k + 1],
                    pipe["radius"],
                    palette[idx % len(palette)],
                    lbl,
                    showlegend=(k == 0),
                )
            if len(wps) > 2:
                bends = np.array(wps[1:-1])
                fig.add_trace(
                    go.Scatter3d(
                        x=bends[:, 0],
                        y=bends[:, 1],
                        z=bends[:, 2],
                        mode="markers",
                        marker=dict(size=5, color="#0f172a"),
                        showlegend=False,
                    )
                )

        pts = np.array([pipe["start"], pipe["end"]])
        fig.add_scatter3d(
            x=pts[:, 0],
            y=pts[:, 1],
            z=pts[:, 2],
            mode="markers+text",
            text=[f"S{idx + 1}", f"E{idx + 1}"],
            textposition="top center",
            marker=dict(color=palette[idx] if res["validated"] else "#b12b35", size=6),
            hoverinfo="x+y+z+text",
        )
    axis = dict(backgroundcolor="#F1F5F8", gridcolor="#CFDBE4", showbackground=True, zeroline=False)
    fig.update_layout(
        paper_bgcolor="#f1f5f8",
        showlegend=False,
        scene=dict(
            xaxis=dict(**axis, title="X / m", range=[0, 10]),
            yaxis=dict(**axis, title="Y / m", range=[0, 8]),
            zaxis=dict(**axis, title="Z / m", range=[0, 3.5]),
            aspectmode="data",
            camera=dict(eye=dict(x=1.05, y=-1.24, z=1.16), projection=dict(type="orthographic")),
        ),
        height=475,
        margin=dict(t=0, l=5, b=5, r=5),
    )
    return fig


def main():
    st.set_page_config(page_title="BIM MEP Router · Pipe study", layout="wide")
    st.markdown(
        """<style>
    .block-container {padding-top:3rem;padding-bottom:2rem;max-width:1550px}
    h1 {font-size:2rem!important;letter-spacing:-.04em;padding:0 0 .4rem!important}
    h2 {font-size:1.24rem!important;letter-spacing:-.02em}
    div[data-testid="stMetricValue"] {font-size:1.75rem;font-weight:600;letter-spacing:-.025em}
    div[data-testid="stMetric"] {border-top:2px solid #96bbbe;padding-top:6px}
    [data-testid="stSidebar"] h2 {font-size:1.24rem!important}
    </style>""",
        unsafe_allow_html=True,
    )
    with st.sidebar:
        st.header("BIM MEP Router")
        st.caption("IFC4   /   ORTHOGONAL PIPE STUDY")
        step = st.selectbox("Grid spacing (m)", [0.25, 0.125])
        clearance = st.slider("Surface clearance (m)", 0.05, 0.35, 0.12, 0.01)
        weight = st.slider("Penalty per bend (m)", 0.0, 5.0, 1.5, 0.25)
        st.divider()
        x = st.slider("Column C1 shift along X (m)", -1.5, 2.5, 0.0, 0.25)
        y = st.slider("Column C1 shift along Y (m)", -1.0, 1.5, 0.0, 0.25)
        show = st.checkbox("Show original paths", value=True)
        sealed = st.checkbox("Close the room with a barrier")
        st.caption(
            "Cost = length + penalty × bends. All six room faces constrain the pipe envelope. Routes reserve space in priority order."
        )
    sc = build_room_scenario(x, y)
    if sealed:
        sc["obstacles"].append(
            dict(id="Barrier", type="IfcWall", min=[4.95, 0, 0], max=[5.05, 8, 3.5])
        )
    clashes = detect_clashes(sc["obstacles"], sc["pipes"], clearance)
    routes = route_all(sc, clearance=clearance, bend_weight=weight, step=step)
    valid = [r for r in routes.values() if r["validated"]]
    st.title("Pipe routing study")
    st.caption(
        "PLANT ROOM   /   10 × 8 × 3.5 m     ·     Chilled water in blue     ·     Sprinkler in green     ·     Return in violet"
    )
    for col, (label, value) in zip(
        st.columns(4),
        [
            ("Validated pipes", f"{len(valid)} / 3"),
            ("Initial obstacle clashes", len(clashes)),
            ("Expanded states", f"{sum(r['nodes_expanded'] for r in routes.values()):,}"),
            ("Solve time", f"{sum(r['solve_time_ms'] for r in routes.values()):.1f} ms"),
        ],
    ):
        col.metric(label, value)
    if len(valid) != len(routes):
        st.error("Incomplete layout. Failed paths are excluded from IFC and reported below.")
    st.plotly_chart(scene(sc, routes, show), config={"displayModeBar": False})
    st.caption(
        "S and E mark endpoints. Solid pipes passed continuous checks."
        + (" Red dashes show the original paths." if show else "")
    )
    st.dataframe(
        [
            {
                "Priority": i,
                "Pipe": key.split("_")[1],
                "Validation": "PASSED" if r["validated"] else r["status"],
                "Length (m)": r["length_m"] if r["validated"] else None,
                "Bends": r["num_bends"] if r["validated"] else None,
                "Cost (m)": r["cost_m"],
                "States": r["nodes_expanded"],
                "Solve (ms)": round(r["solve_time_ms"], 2),
            }
            for i, (key, r) in enumerate(routes.items(), 1)
        ],
        hide_index=True,
    )
    if valid:
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "pipes.ifc"
            try:
                segments = export_ifc4_model(sc, routes, path)
            except Exception as exc:
                st.error(f"IFC verification failed. {exc}")
            else:
                st.download_button(
                    f"Download verified IFC4 · {segments} straight segments",
                    path.read_bytes(),
                    file_name="pipes.ifc",
                    type="primary",
                )
    st.caption("Geometric study only. No elbows, ports, hydraulic checks or code compliance.")
    with st.expander("Path coordinates and stage times"):
        st.json(routes)


if __name__ == "__main__":
    main()
