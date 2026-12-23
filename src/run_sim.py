"""Run a point-to-point fixed-wing flight simulation."""

from __future__ import annotations

import argparse
import math
from pathlib import Path

from src.aircraft import AircraftConfig, AircraftState, FixedWingAircraft
from src.visualization import save_flight_plot


def distance_3d(state: AircraftState, target: tuple[float, float, float]) -> float:
    return math.sqrt(
        (state.east_m - target[0]) ** 2
        + (state.north_m - target[1]) ** 2
        + (state.alt_m - target[2]) ** 2
    )


def run_simulation(config: AircraftConfig) -> tuple[list[AircraftState], bool, str]:
    aircraft = FixedWingAircraft(config)
    state = aircraft.reset()
    history: list[AircraftState] = [state]

    max_steps = int(config.max_time_s / config.dt)
    reached = False
    reason = "timeout"

    for _ in range(max_steps):
        state = aircraft.step_toward_waypoint(
            target_east_m=config.target_enu[0],
            target_north_m=config.target_enu[1],
            target_alt_m=config.target_enu[2],
            target_speed_mps=config.cruise_speed_mps,
        )
        history.append(state)

        if state.alt_m <= 1.0:
            reason = "ground_collision"
            break

        if distance_3d(state, config.target_enu) <= config.arrival_radius_m:
            reached = True
            reason = "reached_target"
            break

    return history, reached, reason


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Simulate Aircraft 1 flying from A to B in JSBSim.")
    parser.add_argument("--model", default="c172p", help="JSBSim aircraft model name (default: c172p)")
    parser.add_argument(
        "--origin",
        type=float,
        nargs=2,
        default=[40.0, -105.0],
        metavar=("LAT", "LON"),
        help="Earth origin (lat lon in degrees) for local ENU (0, 0)",
    )
    parser.add_argument("--start", type=float, nargs=3, default=[0.0, 0.0, 400.0], metavar=("E", "N", "ALT"))
    parser.add_argument("--target", type=float, nargs=3, default=[2000.0, 1500.0, 500.0], metavar=("E", "N", "ALT"))
    parser.add_argument("--heading", type=float, default=0.0, help="Initial heading in degrees (0=North, 90=East)")
    parser.add_argument("--speed", type=float, default=50.0, help="Target cruise airspeed in m/s")
    parser.add_argument("--max-bank", type=float, default=30.0, help="Max bank angle in degrees")
    parser.add_argument("--arrival-radius", type=float, default=50.0, help="Arrival radius around target in meters")
    parser.add_argument("--max-time", type=float, default=120.0, help="Max simulation time in seconds")
    parser.add_argument("--output", type=Path, default=Path("outputs/flight.html"), help="Output HTML plot path")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config = AircraftConfig(
        aircraft_model=args.model,
        origin_lat_deg=args.origin[0],
        origin_lon_deg=args.origin[1],
        start_enu=tuple(args.start),
        target_enu=tuple(args.target),
        initial_heading_deg=args.heading,
        cruise_speed_mps=args.speed,
        max_bank_deg=args.max_bank,
        arrival_radius_m=args.arrival_radius,
        max_time_s=args.max_time,
    )

    history, reached, reason = run_simulation(config)
    final = history[-1]
    min_dist = min(distance_3d(s, config.target_enu) for s in history)
    avg_speed = sum(s.airspeed_mps for s in history) / len(history)

    save_flight_plot(history, config, args.output)

    print("=== Aircraft 1 Simulation Summary ===")
    print(f"Model:          {config.aircraft_model}")
    print(f"Status:         {reason} (reached={reached})")
    print(f"Flight time:    {final.time_s:.1f} s")
    print(f"Final pos ENU:  ({final.east_m:.1f}, {final.north_m:.1f}, {final.alt_m:.1f}) m")
    print(f"Target pos ENU: ({config.target_enu[0]:.1f}, {config.target_enu[1]:.1f}, {config.target_enu[2]:.1f}) m")
    print(f"Min dist to B:  {min_dist:.1f} m")
    print(f"Avg airspeed:   {avg_speed:.1f} m/s (target {config.cruise_speed_mps:.1f} m/s)")
    print(f"Plot saved to:  {args.output}")


if __name__ == "__main__":
    main()
