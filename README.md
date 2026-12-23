# vardogr

Fixed-wing flight simulation built on [JSBSim](https://jsbsim.sourceforge.net/), packaged in Docker so you only need **Docker Desktop** to run it.

## Quick Start

Build the container image once:

```bash
docker compose build
```

Run the default point-to-point simulation (Aircraft 1 flying from Point A to Point B):

```bash
docker compose run --rm sim
```

This generates an interactive 3D flight path and telemetry report at `outputs/flight.html`—open it in any browser to inspect the trajectory, altitude, distance to target, and airspeed.

## Customizing Parameters

Pass CLI flags directly to `src.run_sim` to experiment with different speeds, headings, bank limits, Earth origins, and waypoints:

```bash
docker compose run --rm sim python -m src.run_sim \
  --origin 40.0 -105.0 \
  --start 0 0 400 \
  --target 2000 1500 500 \
  --heading 230 \
  --speed 55 \
  --max-bank 35 \
  --output outputs/custom_flight.html
```

Run `--help` to see all available options:

```bash
docker compose run --rm sim python -m src.run_sim --help
```

## Project Layout

- `Dockerfile` / `docker-compose.yml` — Self-contained Python 3.11 + JSBSim + Plotly environment.
- `src/coords.py` — Converts JSBSim geodetic coordinates (`lat`, `lon`, `alt`) to local flat-earth `ENU` meters.
- `src/aircraft.py` — JSBSim `FGFDMExec` wrapper (`c172p` by default) with an air-start trim and cascaded PID autopilot.
- `src/visualization.py` — Builds interactive Plotly 3D trajectory and telemetry HTML reports.
- `src/run_sim.py` — CLI entry point that runs the point-to-point flight and calls `visualization.py`.
