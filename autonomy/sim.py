"""Closed-loop simulation: Ground C2 <-> link <-> Air C2 <-> Mission Autonomy <-> vehicle.

    sim = Simulation.from_plans([...ICD-002 files...], seed=1)
    sim.link_outage("TERN-1", 600, 900)
    sim.run(2000)
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from pathlib import Path

import yaml
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

from . import guidance
from .c2 import AirC2, GroundC2, Link, LinkConfig
from .executive import MissionAutonomy
from .plan import MissionPlan, load
from .vehicle import Vehicle, VehicleParams

XY = tuple[float, float]


@dataclass
class Sample:
    t: float
    true: XY
    est: XY
    mode: str
    energy_wh: float
    est_err: float
    link_ok: bool
    lost_for: float = 0.0  # seconds without link, as Mission Autonomy counts it (planned windows excluded)


@dataclass
class Track:
    samples: list[Sample] = field(default_factory=list)
    xte: list[tuple[float, float, float]] = field(default_factory=list)  # (t, |xte|, distance from segment ends)
    min_nfz_distance: float = math.inf
    nfz_incursion: bool = False


class Simulation:
    def __init__(self, plans: list[MissionPlan], seed: int = 0, dt: float = 0.1,
                 link_cfg: LinkConfig | None = None, vehicle_params: VehicleParams | None = None):
        self.dt = dt
        self.t = 0.0
        self.rng = random.Random(seed)
        self.plans = {p.vehicle_id: p for p in plans}
        self.gcs = GroundC2(list(self.plans))
        self.links: dict[str, Link] = {}
        self.autonomy: dict[str, MissionAutonomy] = {}
        self.tracks: dict[str, Track] = {}
        cfg = link_cfg or LinkConfig(range_m=plans[0].link_range_m)
        for i, (vid, plan) in enumerate(self.plans.items()):
            v = Vehicle(vid, vehicle_params or VehicleParams(), rng=random.Random(seed * 100 + i))
            self.autonomy[vid] = MissionAutonomy(v, plan, AirC2(vid))
            self.links[vid] = Link(cfg, random.Random(seed * 1000 + i))
            self.tracks[vid] = Track()
        zones = [Polygon(z) for z in plans[0].no_fly_zones]
        self.nfz = unary_union(zones) if zones else None
        self.targets: list[XY] = []
        self._gnss_events: list[tuple[float, str, bool]] = []
        self._power_events: list[tuple[float, str, float]] = []
        self._commands: list[tuple[float, str, str, XY | None]] = []

    # ------------------------------------------------------------------ setup
    @classmethod
    def from_plans(cls, paths: list[str | Path], **kw) -> "Simulation":
        return cls([load(p) for p in paths], **kw)

    def link_outage(self, vid: str, start: float, end: float = math.inf) -> None:
        self.links[vid].outages.append((start, end))

    def gnss_denied(self, vid: str, start: float, end: float | None = None) -> None:
        self._gnss_events.append((start, vid, False))
        if end is not None:
            self._gnss_events.append((end, vid, True))

    def power_multiplier(self, vid: str, value: float, start: float = 0.0) -> None:
        self._power_events.append((start, vid, value))

    def set_wind(self, east: float, north: float) -> None:
        for ma in self.autonomy.values():
            ma.v.wind = (east, north)

    def initial_energy(self, vid: str, fraction: float) -> None:
        v = self.autonomy[vid].v
        v.energy_wh = fraction * v.p.usable_energy_wh

    def schedule_command(self, t: float, vid: str, kind: str, goto: XY | None = None) -> None:
        self._commands.append((t, vid, kind, goto))

    def target_on_search_route(self, vid: str, fraction: float, offset_m: float = 60.0) -> XY:
        """Place a person in the water on ``vid``'s search pattern, ``fraction`` of the way along it."""
        pts = [w.xy for w in self.plans[vid].waypoints if w.leg_type == "SEARCH"]
        lens = [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
        goal = fraction * sum(lens)
        for i, L in enumerate(lens):
            if goal <= L:
                a, b = pts[i], pts[i + 1]
                f = goal / L if L else 0
                ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
                tgt = (a[0] + f * (b[0] - a[0]) - uy * offset_m, a[1] + f * (b[1] - a[1]) + ux * offset_m)
                self.targets.append(tgt)
                return tgt
            goal -= L
        raise ValueError("fraction out of range")

    # ------------------------------------------------------------------ run
    def run(self, duration_s: float) -> "Simulation":
        steps = int(round(duration_s / self.dt))
        for _ in range(steps):
            self.step()
        return self

    def step(self) -> None:
        t, dt = self.t, self.dt
        for when, vid, ok in self._gnss_events:
            if abs(when - t) < dt / 2:
                self.autonomy[vid].v.set_gnss(ok)
        for when, vid, val in self._power_events:
            if abs(when - t) < dt / 2:
                self.autonomy[vid].v.power_multiplier = val
        for when, vid, kind, goto in self._commands:
            if abs(when - t) < dt / 2:
                self.gcs.command(t, vid, kind, goto)

        # ground -> air
        for vid, msgs in self.gcs.update(t).items():
            ma = self.autonomy[vid]
            for m in msgs:
                self.links[vid].send(t, math.hypot(*ma.v.pos), "up", m)
        for vid, ma in self.autonomy.items():
            link = self.links[vid]
            ma.c2.receive(t, link.deliver(t, "up"))
            ma.tick(t, dt, self.targets)
            for m in ma.c2.periodic(t, lambda: ma.state_report(t)):
                link.send(t, math.hypot(*ma.v.pos), "down", m)
            self.gcs.receive(t, vid, link.deliver(t, "down"))
            self._record(vid, ma)
        self.t = round(t + dt, 9)

    def _record(self, vid: str, ma: MissionAutonomy) -> None:
        tr = self.tracks[vid]
        v = ma.v
        if self.nfz is not None and not v.landed:
            d = self.nfz.distance(Point(v.pos))
            tr.min_nfz_distance = min(tr.min_nfz_distance, d)
            tr.nfz_incursion |= d == 0.0
        if ma.root.active == "MISSION" and not v.landed:
            seg = ma._plan_follower.segment
            if seg is not None:
                e, along, length = guidance.cross_track(v.pos, *seg)
                tr.xte.append((self.t, abs(e), min(along, length - along)))
        if not tr.samples or self.t - tr.samples[-1].t >= 1.0 - 1e-9:
            tr.samples.append(Sample(self.t, v.pos, v.est, ma.bb.mode, v.energy_wh, v.est_err, ma.c2.link_ok,
                                     ma.link_lost_for(self.t)))

    # ------------------------------------------------------------------ queries
    def modes(self, vid: str) -> list[tuple[float, str, str]]:
        return self.autonomy[vid].mode_log

    def first_mode_time(self, vid: str, mode: str, after: float = 0.0) -> float | None:
        for t, m, _ in self.modes(vid):
            if m == mode and t >= after:
                return t
        return None


# ---------------------------------------------------------------------- scenario files
def from_yaml(path: str | Path) -> tuple[Simulation, float, dict]:
    path = Path(path)
    d = yaml.safe_load(path.read_text())
    base = path.parent.parent
    sim = Simulation.from_plans([base / p for p in d["plans"]], seed=d.get("seed", 0), dt=d.get("dt", 0.1),
                                link_cfg=LinkConfig(**d["link"]) if "link" in d else None)
    for f in d.get("faults", []):
        kind = f["type"]
        if kind == "link_outage":
            sim.link_outage(f["vehicle"], f["start"], f.get("end", math.inf))
        elif kind == "gnss_denied":
            sim.gnss_denied(f["vehicle"], f["start"], f.get("end"))
        elif kind == "power_multiplier":
            sim.power_multiplier(f["vehicle"], f["value"], f.get("start", 0.0))
        elif kind == "wind":
            sim.set_wind(f["east"], f["north"])
        elif kind == "initial_energy":
            sim.initial_energy(f["vehicle"], f["fraction"])
        else:
            raise ValueError(f"unknown fault type {kind}")
    for c in d.get("commands", []):
        sim.schedule_command(c["t"], c["vehicle"], c["kind"], tuple(c["goto"]) if c.get("goto") else None)
    for tgt in d.get("targets", []):
        sim.target_on_search_route(tgt["vehicle"], tgt["fraction"])
    return sim, d["duration_s"], d
