"""JSBSim fixed-wing aircraft wrapper with a simple waypoint autopilot."""

from __future__ import annotations

import math
from dataclasses import dataclass

import jsbsim

from src.coords import (
    FEET_TO_METERS,
    METERS_TO_FEET,
    MPS_TO_KNOTS,
    LocalENUFrame,
    bearing_deg,
    wrap_angle_deg,
)


@dataclass
class AircraftConfig:
    """Configurable parameters for Aircraft 1."""

    aircraft_model: str = "c172p"
    origin_lat_deg: float = 40.0
    origin_lon_deg: float = -105.0
    start_enu: tuple[float, float, float] = (0.0, 0.0, 400.0)
    target_enu: tuple[float, float, float] = (2000.0, 1500.0, 500.0)
    initial_heading_deg: float = 0.0
    cruise_speed_mps: float = 50.0
    max_bank_deg: float = 30.0
    max_pitch_deg: float = 15.0
    arrival_radius_m: float = 50.0
    dt: float = 1.0 / 60.0
    max_time_s: float = 120.0


@dataclass
class AircraftState:
    """Snapshot of aircraft state in SI units (meters, m/s, degrees)."""

    time_s: float
    lat_deg: float
    lon_deg: float
    east_m: float
    north_m: float
    alt_m: float
    airspeed_mps: float
    groundspeed_mps: float
    roll_deg: float
    pitch_deg: float
    heading_deg: float
    alpha_deg: float
    throttle: float
    aileron: float
    elevator: float


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class FixedWingAircraft:
    """Wraps a single JSBSim FGFDMExec instance and a cascaded PID autopilot."""

    def __init__(self, config: AircraftConfig, frame: LocalENUFrame | None = None):
        self.config = config
        self.frame = frame or LocalENUFrame(
            origin_lat_deg=config.origin_lat_deg,
            origin_lon_deg=config.origin_lon_deg,
        )

        # Passing None uses the aircraft/engine data bundled with the jsbsim package.
        self.fdm = jsbsim.FGFDMExec(None)
        self.fdm.set_debug_level(0)
        if not self.fdm.load_model(self.config.aircraft_model):
            raise RuntimeError(f"Failed to load JSBSim model '{self.config.aircraft_model}'")
        self.fdm.set_dt(self.config.dt)

        # Integrators for the autopilot loops
        self._alt_integral = 0.0
        self._speed_integral = 0.0
        self._base_throttle = 0.5

    def reset(self) -> AircraftState:
        """Initialize the aircraft in mid-air at start_enu and attempt trim."""
        east, north, alt = self.config.start_enu
        lat_deg, lon_deg, alt_m = self.frame.enu_to_geodetic(east, north, alt)

        self.fdm["ic/lat-geod-deg"] = lat_deg
        self.fdm["ic/long-gc-deg"] = lon_deg
        self.fdm["ic/h-sl-ft"] = alt_m * METERS_TO_FEET
        self.fdm["ic/psi-true-deg"] = self.config.initial_heading_deg % 360.0
        self.fdm["ic/vc-kts"] = self.config.cruise_speed_mps * MPS_TO_KNOTS
        self.fdm["ic/gamma-deg"] = 0.0
        self.fdm["ic/phi-deg"] = 0.0
        self.fdm["ic/theta-deg"] = 0.0

        self.fdm.run_ic()
        # Start all engines/motors
        self.fdm["propulsion/set-running"] = -1

        # Trim for steady level flight (mode 1 = full trim).
        # If trim fails to converge for an extreme config, fall back cleanly.
        try:
            self.fdm.do_trim(1)
            self._base_throttle = float(self.fdm["fcs/throttle-cmd-norm"])
        except RuntimeError:
            self._base_throttle = 0.55
            self.fdm["fcs/throttle-cmd-norm"] = self._base_throttle

        self._alt_integral = 0.0
        self._speed_integral = 0.0
        return self.get_state()

    def get_state(self) -> AircraftState:
        """Read current JSBSim state and convert to SI / local ENU."""
        lat_deg = float(self.fdm["position/lat-geod-deg"])
        lon_deg = float(self.fdm["position/long-gc-deg"])
        alt_m = float(self.fdm["position/h-sl-ft"]) * FEET_TO_METERS
        east_m, north_m, _ = self.frame.geodetic_to_enu(lat_deg, lon_deg, alt_m)

        vn_mps = float(self.fdm["velocities/v-north-fps"]) * FEET_TO_METERS
        ve_mps = float(self.fdm["velocities/v-east-fps"]) * FEET_TO_METERS
        groundspeed_mps = math.hypot(vn_mps, ve_mps)

        return AircraftState(
            time_s=float(self.fdm["simulation/sim-time-sec"]),
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            east_m=east_m,
            north_m=north_m,
            alt_m=alt_m,
            airspeed_mps=float(self.fdm["velocities/vt-fps"]) * FEET_TO_METERS,
            groundspeed_mps=groundspeed_mps,
            roll_deg=math.degrees(float(self.fdm["attitude/phi-rad"])),
            pitch_deg=math.degrees(float(self.fdm["attitude/theta-rad"])),
            heading_deg=math.degrees(float(self.fdm["attitude/psi-rad"])) % 360.0,
            alpha_deg=float(self.fdm["aero/alpha-deg"]),
            throttle=float(self.fdm["fcs/throttle-cmd-norm"]),
            aileron=float(self.fdm["fcs/aileron-cmd-norm"]),
            elevator=float(self.fdm["fcs/elevator-cmd-norm"]),
        )

    def step_toward_waypoint(
        self,
        target_east_m: float,
        target_north_m: float,
        target_alt_m: float,
        target_speed_mps: float,
    ) -> AircraftState:
        """Compute autopilot controls toward a 3D waypoint and advance JSBSim by dt."""
        state = self.get_state()
        dt = self.config.dt

        # --- 1. Lateral control: Heading -> Desired Bank -> Aileron ---
        desired_heading_deg = bearing_deg(
            state.east_m, state.north_m, target_east_m, target_north_m
        )
        heading_err_deg = wrap_angle_deg(desired_heading_deg - state.heading_deg)
        desired_roll_deg = _clamp(
            0.8 * heading_err_deg,
            -self.config.max_bank_deg,
            self.config.max_bank_deg,
        )
        roll_err_deg = desired_roll_deg - state.roll_deg
        roll_rate_dps = math.degrees(float(self.fdm["velocities/p-rad_sec"]))
        aileron_cmd = _clamp(0.03 * roll_err_deg - 0.008 * roll_rate_dps, -1.0, 1.0)

        # --- 2. Longitudinal control: Altitude -> Desired Pitch -> Elevator ---
        alt_err_m = target_alt_m - state.alt_m
        self._alt_integral = _clamp(self._alt_integral + alt_err_m * dt, -30.0, 30.0)
        desired_pitch_deg = _clamp(
            0.35 * alt_err_m + 0.02 * self._alt_integral,
            -self.config.max_pitch_deg,
            self.config.max_pitch_deg,
        )
        pitch_err_deg = desired_pitch_deg - state.pitch_deg
        pitch_rate_dps = math.degrees(float(self.fdm["velocities/q-rad_sec"]))
        # In JSBSim, negative elevator-cmd-norm pitches nose UP.
        elevator_cmd = _clamp(-(0.05 * pitch_err_deg - 0.015 * pitch_rate_dps), -1.0, 1.0)

        # --- 3. Airspeed control: Airspeed Error -> Throttle ---
        speed_err_mps = target_speed_mps - state.airspeed_mps
        self._speed_integral = _clamp(self._speed_integral + speed_err_mps * dt, -10.0, 10.0)
        throttle_cmd = _clamp(
            self._base_throttle + 0.08 * speed_err_mps + 0.02 * self._speed_integral,
            0.0,
            1.0,
        )

        # Apply control commands to JSBSim
        self.fdm["fcs/aileron-cmd-norm"] = aileron_cmd
        self.fdm["fcs/elevator-cmd-norm"] = elevator_cmd
        self.fdm["fcs/rudder-cmd-norm"] = 0.0
        self.fdm["fcs/throttle-cmd-norm"] = throttle_cmd

        self.fdm.run()
        return self.get_state()
