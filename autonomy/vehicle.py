"""Air-vehicle stand-in: kinematics, navigation estimate, energy and EO/IR detector.

Deliberately simple (point mass, coordinated turns, constant airspeed). It is
only accurate enough to exercise the autonomy and C2 logic. Real flight dynamics
belong to the bought-in flight control system, which is outside this design.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

XY = tuple[float, float]


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class VehicleParams:
    cruise_speed: float = 25.0  # m/s
    max_turn_rate: float = math.radians(15)  # rad/s -> ~95 m turn radius
    cruise_power_w: float = 450.0
    usable_energy_wh: float = 4000.0
    takeoff_energy_wh: float = 75.0  # vertical take-off + transition
    landing_energy_wh: float = 75.0  # transition + vertical landing
    nominal_pos_error_m: float = 5.0
    denied_error_growth_mps: float = 2.0  # reported EHPE growth without GNSS (conservative)
    denied_drift_mps: float = 1.2  # actual dead-reckoning drift
    sweep_width_m: float = 600.0
    detect_rate_per_s: float = 0.5  # in-swath detection hazard rate
    false_alarm_rate_per_s: float = 1 / 600
    turbulence_deg: float = 0.4  # per-step random heading disturbance (std)


@dataclass
class Vehicle:
    vid: str
    p: VehicleParams = field(default_factory=VehicleParams)
    x: float = 0.0
    y: float = 0.0
    heading: float = -math.pi / 2  # facing south (out to sea)
    energy_wh: float | None = None
    power_multiplier: float = 1.0  # >1 models icing / degraded propulsion
    wind: XY = (0.0, 0.0)  # m/s, east/north; ground velocity = air velocity + wind
    gnss_ok: bool = True
    landed: bool = False
    est_x: float = 0.0
    est_y: float = 0.0
    est_err: float = 5.0
    observed_power_w: float = 0.0
    est_vel: XY = (0.0, 0.0)  # GNSS ground velocity (held at last good value when denied)
    rng: random.Random = field(default_factory=lambda: random.Random(0))
    _drift_dir: float = 0.0
    _airborne: bool = False

    def __post_init__(self):
        if self.energy_wh is None:
            self.energy_wh = self.p.usable_energy_wh
        self.est_x, self.est_y = self.x, self.y
        self.est_err = self.p.nominal_pos_error_m
        self.observed_power_w = self.p.cruise_power_w
        self._drift_dir = self.rng.uniform(-math.pi, math.pi)

    @property
    def pos(self) -> XY:
        return (self.x, self.y)

    @property
    def est(self) -> XY:
        return (self.est_x, self.est_y)

    def set_gnss(self, ok: bool) -> None:
        if ok and not self.gnss_ok:
            self.est_x, self.est_y = self.x, self.y
            self.est_err = self.p.nominal_pos_error_m
        self.gnss_ok = ok

    def step(self, dt: float, course_cmd: float) -> None:
        if self.landed:
            return
        if not self._airborne:
            self.energy_wh -= self.p.takeoff_energy_wh
            self._airborne = True
        err = wrap(course_cmd - self.heading)
        max_d = self.p.max_turn_rate * dt
        self.heading = wrap(self.heading + max(-max_d, min(max_d, err))
                            + math.radians(self.rng.gauss(0, self.p.turbulence_deg)))
        v = self.p.cruise_speed
        dx = (v * math.cos(self.heading) + self.wind[0]) * dt
        dy = (v * math.sin(self.heading) + self.wind[1]) * dt
        self.x += dx
        self.y += dy

        if self.gnss_ok:
            self.est_vel = (dx / dt + self.rng.gauss(0, 0.1), dy / dt + self.rng.gauss(0, 0.1))
            n = self.p.nominal_pos_error_m / 2
            self.est_x = self.x + self.rng.gauss(0, n)
            self.est_y = self.y + self.rng.gauss(0, n)
            self.est_err = self.p.nominal_pos_error_m
        else:  # dead reckoning: integrate commanded motion, which drifts from truth
            self.est_x += dx - self.p.denied_drift_mps * math.cos(self._drift_dir) * dt
            self.est_y += dy - self.p.denied_drift_mps * math.sin(self._drift_dir) * dt
            self.est_err += self.p.denied_error_growth_mps * dt

        power = self.p.cruise_power_w * self.power_multiplier
        self.energy_wh -= power * dt / 3600.0
        alpha = min(1.0, dt / 60.0)  # 60 s EWMA of observed power
        self.observed_power_w += alpha * (power - self.observed_power_w)

    def land(self) -> None:
        self.energy_wh -= self.p.landing_energy_wh
        self.landed = True

    # ---------------------------------------------------------------- detector
    def sense(self, dt: float, targets: list[XY]) -> list[tuple[XY, float]]:
        """Return detections as (estimated position, confidence)."""
        out = []
        half = self.p.sweep_width_m / 2
        for t in targets:
            if math.dist(self.pos, t) <= half and self.rng.random() < self.p.detect_rate_per_s * dt:
                # Reported in the aircraft's (possibly drifted) navigation frame.
                ox, oy = self.est_x - self.x, self.est_y - self.y
                out.append(((t[0] + ox + self.rng.gauss(0, 15), t[1] + oy + self.rng.gauss(0, 15)),
                            self.rng.uniform(0.82, 0.97)))
        if self.rng.random() < self.p.false_alarm_rate_per_s * dt:
            ang = self.rng.uniform(-math.pi, math.pi)
            r = self.rng.uniform(0, half)
            out.append(((self.est_x + r * math.cos(ang), self.est_y + r * math.sin(ang)), self.rng.uniform(0.3, 0.75)))
        return out
