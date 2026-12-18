"""ICD-002 MissionPlan consumer (SYS-MP-007, consumer side).

Plans are validated against the same JSON Schema the planner validates against
before export. A plan that fails validation is rejected and never flown.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import jsonschema

SCHEMA_PATH = Path(__file__).resolve().parent.parent / "interfaces" / "icd-002-mission-plan.schema.json"
_VALIDATOR = jsonschema.Draft202012Validator(json.loads(SCHEMA_PATH.read_text()))
EARTH_RADIUS_M = 6_371_000.0

XY = tuple[float, float]


class PlanRejected(ValueError):
    pass


@dataclass(frozen=True)
class Frame:
    lat0: float
    lon0: float

    def to_xy(self, lat: float, lon: float) -> XY:
        x = math.radians(lon - self.lon0) * EARTH_RADIUS_M * math.cos(math.radians(self.lat0))
        y = math.radians(lat - self.lat0) * EARTH_RADIUS_M
        return (x, y)

    def to_latlon(self, x: float, y: float) -> tuple[float, float]:
        lat = self.lat0 + math.degrees(y / EARTH_RADIUS_M)
        lon = self.lon0 + math.degrees(x / (EARTH_RADIUS_M * math.cos(math.radians(self.lat0))))
        return lat, lon


@dataclass
class Waypoint:
    xy: XY
    leg_type: str


@dataclass
class MissionPlan:
    plan_id: str
    vehicle_id: str
    frame: Frame
    waypoints: list[Waypoint]
    rally: XY
    no_fly_zones: list[list[XY]]
    link_range_m: float
    nfz_buffer_m: float
    raw: dict
    link_windows: list[tuple[int, int, float]] = field(default_factory=list)  # (fromSeq, toSeq, duration s)
    forecast_wind: XY = (0.0, 0.0)
    predicted_energy_wh: float = 0.0


def validate(doc: dict) -> None:
    errors = list(_VALIDATOR.iter_errors(doc))
    if errors:
        e = errors[0]
        raise PlanRejected(f"ICD-002 violation at {'/'.join(map(str, e.path)) or '<root>'}: {e.message}")


def from_dict(doc: dict) -> MissionPlan:
    validate(doc)
    f = Frame(doc["launch"]["lat"], doc["launch"]["lon"])
    return MissionPlan(
        plan_id=doc["planId"],
        vehicle_id=doc["vehicleId"],
        frame=f,
        waypoints=[Waypoint(f.to_xy(w["lat"], w["lon"]), w["legType"]) for w in doc["waypoints"]],
        rally=f.to_xy(doc["rallyPoint"]["lat"], doc["rallyPoint"]["lon"]),
        no_fly_zones=[[f.to_xy(lat, lon) for lat, lon in z] for z in doc.get("noFlyZones", [])],
        link_range_m=doc["constraints"]["linkRange_m"],
        nfz_buffer_m=doc["constraints"]["nfzBuffer_m"],
        raw=doc,
        link_windows=[(w["fromSeq"], w["toSeq"], w["predictedDuration_s"]) for w in doc.get("plannedLinkLoss", [])],
        forecast_wind=(doc.get("forecastWind", {}).get("east_mps", 0.0), doc.get("forecastWind", {}).get("north_mps", 0.0)),
        predicted_energy_wh=doc["predicted"]["energy_Wh"],
    )


def load(path: str | Path) -> MissionPlan:
    return from_dict(json.loads(Path(path).read_text()))
