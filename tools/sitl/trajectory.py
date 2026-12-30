"""Reference trajectory for the stage 1 tracking test. Pure math, no I/O.

Coordinates are ENU in metres relative to the show origin (the takeoff point
on the ground): east, north, up. The copter starts at (0, 0, alt_base_m), the
point where it hovers after takeoff, and flies counter-clockwise (seen from
above) around a circle whose centre lies radius_m east of the start:

    theta = s(t) / R                    s: distance flown along the circle
    E = R - R cos(theta)
    N = -R sin(theta)
    U = alt_base + alt_amplitude * sin(theta)

The horizontal speed ds/dt rises from 0 to speed_mps during the first ramp_s
seconds and falls back to 0 during the last ramp_s seconds, following the
smootherstep 10u^3 - 15u^4 + 6u^5. Speed and acceleration are therefore zero
at both ends and the acceleration is continuous everywhere. The altitude
moves with theta, so it starts and stops smoothly as well.
"""

import math
from dataclasses import dataclass
from typing import NamedTuple


class Vec3(NamedTuple):
    e: float
    n: float
    u: float


class State(NamedTuple):
    pos: Vec3  # m
    vel: Vec3  # m/s
    acc: Vec3  # m/s^2


def _smootherstep(u):
    """Returns (S(u), s(u), s'(u)): integral, value and slope of the smootherstep."""
    s_int = u**4 * (2.5 - 3.0 * u + u * u)  # S(1) = 0.5
    s = u**3 * (10.0 - 15.0 * u + 6.0 * u * u)
    ds = 30.0 * u * u * (1.0 - u) ** 2
    return s_int, s, ds


@dataclass(frozen=True)
class CircleTrajectory:
    # Stage 1 task: circle of radius 10 m, 3 m/s, 60 s, altitude 10 m +/- 2 m.
    radius_m: float = 10.0
    speed_mps: float = 3.0
    duration_s: float = 60.0
    alt_base_m: float = 10.0
    alt_amplitude_m: float = 2.0
    # "Gentle start and end" = 5 s ramps (decided on 2026-12-30). Peak
    # tangential acceleration is 1.875 * speed / ramp = 1.1 m/s^2, below the
    # default WP_ACC of 2.5 m/s^2 (WPNAV_ACCELERATION_MS, AC_WPNav.h,
    # Copter-4.7.3) that limits GUIDED (ModeGuided::pva_control_start).
    ramp_s: float = 5.0

    def __post_init__(self):
        if self.radius_m <= 0 or self.speed_mps <= 0 or self.ramp_s <= 0:
            raise ValueError("radius, speed and ramp must be positive")
        if self.duration_s < 2 * self.ramp_s:
            raise ValueError("duration must hold both ramps")

    def _along(self, t):
        """Distance, speed and tangential acceleration along the circle at time t."""
        T, Tr, V = self.duration_s, self.ramp_s, self.speed_mps
        if t <= Tr:
            s_int, s, ds = _smootherstep(t / Tr)
            return V * Tr * s_int, V * s, V * ds / Tr
        if t >= T - Tr:
            s_int, s, ds = _smootherstep((T - t) / Tr)
            return V * (T - Tr) - V * Tr * s_int, V * s, -V * ds / Tr
        return V * (t - Tr / 2), V, 0.0

    def sample(self, t: float) -> State:
        """State at time t [s]; before 0 and after duration_s the copter holds."""
        t = min(max(t, 0.0), self.duration_s)
        dist, speed, accel = self._along(t)
        R, A = self.radius_m, self.alt_amplitude_m
        th, w, al = dist / R, speed / R, accel / R  # angle, rate, angular accel
        c, s = math.cos(th), math.sin(th)
        pos = Vec3(R - R * c, -R * s, self.alt_base_m + A * s)
        vel = Vec3(R * s * w, -R * c * w, A * c * w)
        acc = Vec3(
            R * c * w * w + R * s * al,
            R * s * w * w - R * c * al,
            -A * s * w * w + A * c * al,
        )
        return State(pos, vel, acc)

    def setpoint_times(self, period_s: float):
        """Times of the streamed setpoints: 0, period, ..., duration (inclusive)."""
        count = round(self.duration_s / period_s)
        if abs(count * period_s - self.duration_s) > 1e-9:
            raise ValueError("duration must be a whole number of periods")
        return [k * period_s for k in range(count + 1)]


@dataclass(frozen=True)
class Runaway:
    """A target that leaves the trajectory on a straight line (stage 2 e).

    From t_from on, the horizontal velocity of `start` (the trajectory's state
    at t_from) is kept and the altitude is held: a choreography that flies out
    of the allowed area at show speed. Before t_from it stays at `start`.
    """

    start: State
    t_from: float

    def sample(self, t: float) -> State:
        dt = max(t - self.t_from, 0.0)
        p, v = self.start.pos, self.start.vel
        return State(Vec3(p.e + v.e * dt, p.n + v.n * dt, p.u),
                     Vec3(v.e, v.n, 0.0), Vec3(0.0, 0.0, 0.0))
