"""Mission Autonomy: behavior executive and contingency management.

The root of the tree is a fixed-priority Fallback whose children are, in order,
exactly the arbitration order in SYS-MA-008. The geofence is not a child. It
filters the output of whichever child wins, so it outranks all of them.

    GeofenceFilter
    └── Fallback(arbitration)
        ├── Guard(OPERATOR_ABORT)  -> RTL
        ├── Guard(LOW_ENERGY)      -> RTL
        ├── Guard(NAV_DEGRADED)    -> RTL
        ├── Guard(LOST_LINK)       -> rally point, then RTL after 120 s
        ├── Guard(OPERATOR_HOLD)   -> loiter / GOTO
        ├── Guard(DETECTION)       -> orbit detection
        ├── Guard(MISSION)         -> fly plan (TRANSIT / SEARCH)
        └── Guard(MISSION_COMPLETE)-> RTL
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from shapely.geometry import Polygon

from . import guidance
from .bt import Fallback, Guard, Status
from .c2 import AirC2, DetectionReport, ModeChange, StateReport
from .geofence import Geofence, Router
from .plan import MissionPlan
from .vehicle import Vehicle

XY = tuple[float, float]

# Thresholds (each traced to its requirement)
LOST_LINK_TRIGGER_S = 30.0  # SYS-MA-002
RALLY_WAIT_S = 120.0  # SYS-MA-002
NAV_ERROR_LIMIT_M = 50.0  # SYS-MA-004
ENERGY_MARGIN = 1.10  # SYS-MA-005: RTL energy + 10 % ...
ENERGY_FLOOR_WH = 200.0  # ... + 200 Wh (rev C, CP-002)
DETECTION_CONFIDENCE = 0.8  # SYS-MA-006
ORBIT_RADIUS_M = 150.0
HOLD_RADIUS_M = 200.0
RALLY_ARRIVE_M = 250.0
LAND_ARRIVE_M = 60.0
SAME_TARGET_M = 500.0

PRIORITY = [
    "OPERATOR_ABORT",
    "LOW_ENERGY",
    "NAV_DEGRADED",
    "LOST_LINK",
    "OPERATOR_HOLD",
    "DETECTION",
    "MISSION",
    "MISSION_COMPLETE",
]

# Behavior -> externally visible mode (the SysML MissionModes state machine).
MODE_OF = {
    "OPERATOR_ABORT": "RTL",
    "LOW_ENERGY": "RTL",
    "NAV_DEGRADED": "RTL",
    "LOST_LINK": "LOST_LINK",
    "OPERATOR_HOLD": "HOLD",
    "DETECTION": "CONFIRM",
    "MISSION_COMPLETE": "RTL",
}


@dataclass
class Blackboard:
    t: float = 0.0
    course: float | None = None
    abort: bool = False
    rtl_latched: str | None = None  # reason, once a safety RTL has been committed
    hold: bool = False
    hold_reason: str = "OPERATOR"
    hold_point: XY | None = None
    goto: XY | None = None
    lost_link_active: bool = False
    rally_arrived_t: float | None = None
    detection: XY | None = None
    confirmed_targets: list[XY] = field(default_factory=list)
    plan_index: int = 1
    mode: str = "PREFLIGHT"
    reason: str = "NOMINAL"


class MissionAutonomy:
    def __init__(self, vehicle: Vehicle, plan: MissionPlan, air_c2: AirC2):
        self.v = vehicle
        self.plan = plan
        self.c2 = air_c2
        self.bb = Blackboard()
        zones = [Polygon(z) for z in plan.no_fly_zones]
        self.geofence = Geofence(zones)
        self.router = Router(zones, plan.nfz_buffer_m)
        self.launch: XY = (0.0, 0.0)
        self._plan_route = [w.xy for w in plan.waypoints]
        self._plan_follower = guidance.RouteFollower(self._plan_route)
        self._contingency: tuple[str, guidance.RouteFollower] | None = None
        self.mode_log: list[tuple[float, str, str]] = []  # (t, mode, reason)
        self.detection_log: list[tuple[float, XY, float, bool]] = []
        self.nav_alarm_t: float | None = None
        self._rtl_dist = 0.0
        self._window: tuple[tuple[int, int, float], float] | None = None
        self._silence_end_t = -math.inf
        self._window_overrun = False
        self.lost_link_entries: list[float] = []  # link-lost time at each LOST_LINK entry
        self.wind_est: XY = (0.0, 0.0)
        self.wind_compensation = True
        self.wind_aware_geofence = True  # False reproduces the pre-F-5 behaviour
        self._rtl_dist_t: float | None = None
        self.root = Fallback("arbitration", [
            Guard("OPERATOR_ABORT", lambda bb: bb.abort, self._rtl("OPERATOR_ABORT")),
            Guard("LOW_ENERGY", self._energy_low, self._rtl("LOW_ENERGY")),
            Guard("NAV_DEGRADED", self._nav_degraded, self._rtl("NAV_DEGRADED")),
            Guard("LOST_LINK", self._lost_link, self._lost_link_action),
            Guard("OPERATOR_HOLD", lambda bb: bb.hold, self._hold_action),
            Guard("DETECTION", lambda bb: bb.detection is not None, self._orbit_action),
            Guard("MISSION", lambda bb: self._plan_follower.course(self.v.est) is not None, self._mission_action),
            Guard("MISSION_COMPLETE", lambda bb: True, self._rtl("MISSION_COMPLETE")),
        ])

    # ------------------------------------------------------------------ conditions
    def rtl_energy_wh(self) -> float:
        """Energy to fly home along the onboard route at the *observed* power, plus landing.

        Uses observed (not book) power so an unforecast headwind raises the threshold
        as soon as it shows up in consumption. Route length is refreshed every 5 s;
        at 25 m/s it changes by at most 125 m between refreshes (< 0.5 % of a typical return).
        """
        if self._rtl_dist_t is None or self.bb.t - self._rtl_dist_t >= 5.0:
            route = self.router.route(self.v.est, self.launch)
            self._rtl_dist = sum(math.dist(route[i], route[i + 1]) for i in range(len(route) - 1))
            self._rtl_dist_t = self.bb.t
        return self.v.observed_power_w * self._rtl_dist / self.v.p.cruise_speed / 3600 + self.v.p.landing_energy_wh

    def _energy_low(self, bb: Blackboard) -> bool:
        return (bb.rtl_latched == "LOW_ENERGY"
                or self.v.energy_wh <= ENERGY_MARGIN * self.rtl_energy_wh() + ENERGY_FLOOR_WH)

    def _nav_degraded(self, bb: Blackboard) -> bool:
        if bb.rtl_latched == "NAV_DEGRADED":
            return True
        if self.v.est_err > NAV_ERROR_LIMIT_M:
            if self.nav_alarm_t is None:
                self.nav_alarm_t = bb.t
            return True
        return False

    # ------------------------------------------------------------------ planned silence (SYS-MA-010)
    def _update_planned_window(self, t: float) -> None:
        """Track whether the aircraft is flying a planned link-loss window.

        A window covers legs fromSeq .. toSeq-1 of the plan. It only counts while
        the aircraft is actually flying the plan. When the aircraft leaves the
        window, or has been in it longer than declared, the silence ends and the
        normal 30 s lost-link timer starts from that moment.
        """
        on_plan = self.root.active == "MISSION"
        leg = self._plan_follower.i - 1
        win = next((w for w in self.plan.link_windows if w[0] <= leg < w[1]), None) if on_plan else None
        if win is not None and self._window is None:
            self._window = (win, t)
        if self._window is not None:
            (f, to, dur), t0 = self._window
            if win != self._window[0] or t - t0 > dur:
                self._window = None
                self._silence_end_t = t
                if t - t0 > dur:
                    self._window_overrun = True

    @property
    def in_planned_window(self) -> bool:
        return self._window is not None

    def window_remaining_s(self, t: float) -> float:
        if self._window is None:
            return 0.0
        (_, _, dur), t0 = self._window
        return max(0.0, dur - (t - t0))

    def link_lost_for(self, t: float) -> float:
        if self.in_planned_window:
            return 0.0
        return max(0.0, t - max(self.c2.last_ground_hb, self._silence_end_t))

    def _lost_link(self, bb: Blackboard) -> bool:
        if bb.rtl_latched == "LOST_LINK_TIMEOUT":
            return True  # committed to return; a late link recovery does not undo that
        if self.link_lost_for(bb.t) > LOST_LINK_TRIGGER_S:
            bb.lost_link_active = True
        elif bb.lost_link_active and self.c2.link_ok:
            # SYS-MA-003: link regained -> hold for the operator, do not resume.
            bb.lost_link_active = False
            bb.rally_arrived_t = None
            # Hold at the rally point (well inside link range), not where the link came
            # back: that spot is on the edge of coverage and the link flaps (finding F-1).
            bb.hold, bb.hold_point, bb.goto = True, None, self.plan.rally
            bb.hold_reason = "LINK_REGAINED"
            self._contingency = None
        return bb.lost_link_active

    # ------------------------------------------------------------------ actions
    def _follow(self, key: str, goal: XY) -> float | None:
        if self._contingency is None or self._contingency[0] != key:
            self._contingency = (key, guidance.RouteFollower(self.router.route(self.v.est, goal), accept_m=80))
        return self._contingency[1].course(self.v.est)

    def _rtl(self, reason: str):
        def act(bb: Blackboard) -> Status:
            if reason != "MISSION_COMPLETE":
                bb.rtl_latched = bb.rtl_latched or reason
            bb.reason = bb.rtl_latched or reason
            if math.dist(self.v.est, self.launch) <= LAND_ARRIVE_M:
                self.v.land()
                bb.course = self.v.heading
                return Status.SUCCESS
            c = self._follow("RTL", self.launch)
            bb.course = c if c is not None else guidance.orbit(self.v.est, self.launch, 30)
            return Status.RUNNING
        return act

    def _lost_link_action(self, bb: Blackboard) -> Status:
        if bb.rtl_latched == "LOST_LINK_TIMEOUT":
            return self._rtl("LOST_LINK_TIMEOUT")(bb)
        bb.reason = "LINK_LOST"
        rally = self.plan.rally
        if bb.rally_arrived_t is None and math.dist(self.v.est, rally) <= RALLY_ARRIVE_M:
            bb.rally_arrived_t = bb.t
        if bb.rally_arrived_t is not None:
            if bb.t - bb.rally_arrived_t >= RALLY_WAIT_S:
                bb.rtl_latched = "LOST_LINK_TIMEOUT"
                return self._rtl("LOST_LINK_TIMEOUT")(bb)
            bb.course = guidance.orbit(self.v.est, rally, HOLD_RADIUS_M)
            return Status.RUNNING
        c = self._follow("RALLY", rally)
        bb.course = c if c is not None else guidance.orbit(self.v.est, rally, HOLD_RADIUS_M)
        return Status.RUNNING

    def _hold_action(self, bb: Blackboard) -> Status:
        bb.reason = bb.hold_reason
        if bb.goto is not None and math.dist(self.v.est, bb.goto) > HOLD_RADIUS_M:
            c = self._follow(f"GOTO{bb.goto}", bb.goto)
            if c is not None:
                bb.course = c
                return Status.RUNNING
        centre = bb.goto or bb.hold_point or self.v.est
        bb.course = guidance.orbit(self.v.est, centre, HOLD_RADIUS_M)
        return Status.RUNNING

    def _orbit_action(self, bb: Blackboard) -> Status:
        bb.reason = "DETECTION"
        bb.course = guidance.orbit(self.v.est, bb.detection, ORBIT_RADIUS_M)
        return Status.RUNNING

    def _mission_action(self, bb: Blackboard) -> Status:
        bb.reason = "NOMINAL"
        self._contingency = None
        bb.course = self._plan_follower.course(self.v.est)
        return Status.RUNNING

    # ------------------------------------------------------------------ mode
    def current_leg_type(self) -> str:
        i = min(self._plan_follower.i, len(self.plan.waypoints) - 1)
        return self.plan.waypoints[i].leg_type

    def _mode_for(self, behavior: str | None) -> str:
        if self.bb.rtl_latched:
            return "RTL"
        if behavior == "MISSION":
            return {"TRANSIT": "TRANSIT", "SEARCH": "SEARCH", "RETURN": "RTL"}[self.current_leg_type()]
        return MODE_OF.get(behavior or "", "PREFLIGHT")

    # ------------------------------------------------------------------ operator commands
    def handle_commands(self) -> None:
        bb = self.bb
        for cmd in self.c2.inbox:
            if cmd.kind == "ABORT":
                bb.abort = True
            elif cmd.kind == "HOLD":
                bb.hold, bb.hold_point, bb.goto, bb.hold_reason = True, self.v.est, None, "OPERATOR"
            elif cmd.kind == "GOTO":
                bb.hold, bb.goto, bb.hold_reason = True, cmd.goto, "OPERATOR"
            elif cmd.kind == "RESUME":
                bb.hold, bb.goto, bb.hold_point = False, None, None
                if bb.detection is not None:
                    bb.confirmed_targets.append(bb.detection)
                    bb.detection = None
            self._contingency = None
        self.c2.inbox = []

    # ------------------------------------------------------------------ tick
    def tick(self, t: float, dt: float, targets: list[XY]) -> None:
        bb = self.bb
        bb.t = t
        if self.v.landed:
            self._set_mode(t, "LANDED", bb.reason)
            return
        self.c2.update(t)
        self.handle_commands()
        self._update_planned_window(t)

        # DetectionManager: confidence gate, de-duplicate, report immediately.
        if self.bb.mode == "SEARCH":
            for pos, conf in self.v.sense(dt, targets):
                accepted = conf >= DETECTION_CONFIDENCE and bb.detection is None and all(
                    math.dist(pos, c) > SAME_TARGET_M for c in bb.confirmed_targets)
                self.detection_log.append((t, pos, conf, accepted))
                if accepted:
                    bb.detection = pos
                    self.c2.outbox.append(DetectionReport(self.v.vid, self.c2.seq(), t, pos, conf))

        self.root.tick(bb)
        mode = self._mode_for(self.root.active)
        if self.v.landed:
            mode = "LANDED"
        self._set_mode(t, mode, bb.reason)

        # Project ahead at worst-case ground speed (airspeed + wind): in a tailwind the
        # aircraft covers more ground and turns wider than in still air (campaign finding F-5).
        gs_max = self.v.p.cruise_speed + (math.hypot(*self.wind_est) if self.wind_aware_geofence else 0.0)
        course, _ = self.geofence.filter(self.v.est, bb.course, gs_max, self.v.est_err)
        self.v.step(dt, self._heading_for(course, dt))

    def _heading_for(self, course: float, dt: float) -> float:
        """Wind-triangle feed-forward: heading that makes good ``course`` over the ground.

        Wind is estimated as GNSS ground velocity minus air velocity (60 s average).
        Without it, steady crosswind leaves a cross-track offset of
        L * tan(asin(w / V)): 52 m at 10 m/s, 90 m at 15 m/s (finding F-3).
        """
        v = self.v
        if not self.wind_compensation:
            return course
        if v.gnss_ok:
            ax, ay = v.p.cruise_speed * math.cos(v.heading), v.p.cruise_speed * math.sin(v.heading)
            a = min(1.0, dt / 60.0)
            self.wind_est = (self.wind_est[0] + a * (v.est_vel[0] - ax - self.wind_est[0]),
                             self.wind_est[1] + a * (v.est_vel[1] - ay - self.wind_est[1]))
        wx, wy = self.wind_est
        w_left = -wx * math.sin(course) + wy * math.cos(course)
        ratio = max(-0.9, min(0.9, w_left / v.p.cruise_speed))
        return course - math.asin(ratio)

    def _set_mode(self, t: float, mode: str, reason: str) -> None:
        if mode != self.bb.mode:
            if mode == "LOST_LINK":
                self.lost_link_entries.append(self.link_lost_for(t))
            self.c2.outbox.append(ModeChange(self.v.vid, self.c2.seq(), t, self.bb.mode, mode, reason))
            self.mode_log.append((t, mode, reason))
            self.bb.mode = mode

    def state_report(self, t: float) -> StateReport:
        return StateReport(self.v.vid, self.c2.seq(), t, self.v.est, self.bb.mode, self.v.energy_wh,
                           1.0 if self.c2.link_ok else 0.0, self.v.est_err,
                           self.in_planned_window, self.window_remaining_s(t))
