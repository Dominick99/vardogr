"""Interactive Plotly visualizations (3D trajectory and telemetry)."""

from __future__ import annotations

import math
from pathlib import Path

import plotly.graph_objects as go
from plotly.subplots import make_subplots

from src.aircraft import AircraftConfig, AircraftState


def _distance_3d(state: AircraftState, target: tuple[float, float, float]) -> float:
    return math.sqrt(
        (state.east_m - target[0]) ** 2
        + (state.north_m - target[1]) ** 2
        + (state.alt_m - target[2]) ** 2
    )


def save_flight_plot(
    history: list[AircraftState],
    config: AircraftConfig,
    output_path: Path,
) -> None:
    """Save an interactive 3D trajectory + telemetry HTML report."""
    # Subsample slightly for snappy browser rendering (~10 Hz)
    stride = max(1, int(round(0.1 / config.dt)))
    pts = history[::stride]
    if pts[-1] is not history[-1]:
        pts.append(history[-1])

    times = [s.time_s for s in pts]
    easts = [s.east_m for s in pts]
    norths = [s.north_m for s in pts]
    alts = [s.alt_m for s in pts]
    speeds = [s.airspeed_mps for s in pts]
    dists = [_distance_3d(s, config.target_enu) for s in pts]

    fig = make_subplots(
        rows=2,
        cols=2,
        specs=[
            [{"type": "scene", "rowspan": 2}, {"type": "xy"}],
            [None, {"type": "xy"}],
        ],
        subplot_titles=(
            "3D Flight Path (ENU meters)",
            "Altitude & Distance to Target",
            "Airspeed",
        ),
        column_widths=[0.62, 0.38],
        horizontal_spacing=0.08,
        vertical_spacing=0.14,
    )

    # 3D trajectory colored by airspeed
    fig.add_trace(
        go.Scatter3d(
            x=easts,
            y=norths,
            z=alts,
            mode="lines",
            name="Flight Path",
            line=dict(color=speeds, colorscale="Viridis", width=5, colorbar=dict(title="m/s", x=0.56)),
        ),
        row=1,
        col=1,
    )

    # Start & Target markers
    fig.add_trace(
        go.Scatter3d(
            x=[config.start_enu[0]],
            y=[config.start_enu[1]],
            z=[config.start_enu[2]],
            mode="markers+text",
            name="Start (A)",
            text=["Start (A)"],
            textposition="top center",
            marker=dict(size=7, color="green"),
        ),
        row=1,
        col=1,
    )
    fig.add_trace(
        go.Scatter3d(
            x=[config.target_enu[0]],
            y=[config.target_enu[1]],
            z=[config.target_enu[2]],
            mode="markers+text",
            name="Target (B)",
            text=["Target (B)"],
            textposition="top center",
            marker=dict(size=8, color="red", symbol="diamond"),
        ),
        row=1,
        col=1,
    )

    # Altitude & distance vs time
    fig.add_trace(
        go.Scatter(x=times, y=alts, mode="lines", name="Altitude (m)"),
        row=1,
        col=2,
    )
    fig.add_trace(
        go.Scatter(
            x=[times[0], times[-1]],
            y=[config.target_enu[2], config.target_enu[2]],
            mode="lines",
            name="Target Alt (m)",
            line=dict(dash="dash", color="gray"),
        ),
        row=1,
        col=2,
    )
    fig.add_trace(
        go.Scatter(x=times, y=dists, mode="lines", name="Distance to B (m)"),
        row=1,
        col=2,
    )

    # Airspeed vs time
    fig.add_trace(
        go.Scatter(x=times, y=speeds, mode="lines", name="Airspeed (m/s)"),
        row=2,
        col=2,
    )
    fig.add_trace(
        go.Scatter(
            x=[times[0], times[-1]],
            y=[config.cruise_speed_mps, config.cruise_speed_mps],
            mode="lines",
            name="Target Speed (m/s)",
            line=dict(dash="dash", color="gray"),
        ),
        row=2,
        col=2,
    )

    fig.update_layout(
        title=f"Aircraft 1 ({config.aircraft_model}) — Point A to Point B",
        scene=dict(
            xaxis_title="East (m)",
            yaxis_title="North (m)",
            zaxis_title="Altitude (m)",
            aspectmode="data",
        ),
        height=720,
        template="plotly_dark",
    )
    fig.update_xaxes(title_text="Time (s)", row=1, col=2)
    fig.update_xaxes(title_text="Time (s)", row=2, col=2)
    fig.update_yaxes(title_text="Meters", row=1, col=2)
    fig.update_yaxes(title_text="m/s", row=2, col=2)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(output_path)
