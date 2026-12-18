"""Verification tests for Mission Autonomy and C2 system requirements.

Every test runs the closed-loop simulation (Ground C2 <-> link <-> Air C2 <->
behavior tree <-> vehicle) with injected faults, then checks the observable
behavior against the requirement text in sar-uas-mbse/requirements/requirements.yaml.
"""
from __future__ import annotations

import copy
import json
import math
from functools import lru_cache
from pathlib import Path

import pytest
from shapely.geometry import Point

from autonomy import c2 as c2mod
from autonomy import plan as planmod
from autonomy.bt import Status
from autonomy.executive import PRIORITY
from autonomy.sim import Simulation

PLANS = Path(__file__).resolve().parent.parent / "plans" / "coastal_a"
P1 = PLANS / "coastal_a-TERN-1.json"
ALL = sorted(PLANS.glob("*.json"))


def sim1(seed: int = 1, **kw) -> Simulation:
    return Simulation.from_plans([P1], seed=seed, **kw)


# --------------------------------------------------------------------- shared runs
@lru_cache(maxsize=None)
def run_nominal_detection() -> tuple[Simulation, tuple]:
    """MT-1: crosswind 15 m/s, person in water early in TERN-1's search pattern."""
    s = sim1()
    s.set_wind(0, -15)
    tgt = s.target_on_search_route("TERN-1", 0.03)
    s.run(2600)
    return s, tgt


@lru_cache(maxsize=None)
def run_lost_link_regained() -> Simulation:
    """MT-2a: 300 s outage during transit; a HOLD sent into the outage must fail."""
    s = sim1()
    s.link_outage("TERN-1", 600, 900)
    s.schedule_command(700, "TERN-1", "HOLD")
    s.schedule_command(1300, "TERN-1", "RESUME")
    s.run(1500)
    return s


@lru_cache(maxsize=None)
def run_lost_link_permanent() -> Simulation:
    """MT-2b: link never returns -> rally point, wait 120 s, return to launch."""
    s = sim1()
    s.link_outage("TERN-1", 600)
    s.run(3400)
    return s


@lru_cache(maxsize=None)
def run_gnss_denied() -> Simulation:
    """MT-3: GNSS jammed for 10 minutes mid-search."""
    s = sim1()
    s.gnss_denied("TERN-1", 1500, 2100)
    s.run(3400)
    return s


@lru_cache(maxsize=None)
def run_low_energy() -> Simulation:
    """MT-4: launched with 20 % energy and 50 % higher power draw than planned."""
    s = sim1()
    s.initial_energy("TERN-1", 0.20)
    s.power_multiplier("TERN-1", 1.5)
    s.run(4200)
    return s


@lru_cache(maxsize=None)
def run_operator_commands() -> Simulation:
    """MT-5: HOLD, RESUME, GOTO across a no-fly zone, ABORT, then a RESUME that must be ignored."""
    s = sim1()
    s.schedule_command(300, "TERN-1", "HOLD")
    s.schedule_command(400, "TERN-1", "RESUME")
    # GOTO a point south of the port control zone, straight line passes through it.
    plan = s.plans["TERN-1"]
    s.schedule_command(450, "TERN-1", "GOTO", plan.frame.to_xy(50.33 - 0.17, -4.63 + 0.005))
    s.schedule_command(1400, "TERN-1", "RESUME")
    s.schedule_command(1500, "TERN-1", "ABORT")
    s.schedule_command(1600, "TERN-1", "RESUME")
    s.run(2300)
    return s


@lru_cache(maxsize=None)
def run_three_aircraft() -> Simulation:
    s = Simulation.from_plans(ALL, seed=3)
    s.run(900)
    return s


def mode_at(s: Simulation, vid: str, t: float) -> str:
    m = "PREFLIGHT"
    for tt, mode, _ in s.modes(vid):
        if tt <= t:
            m = mode
    return m


# ===================================================================== Mission Autonomy
@pytest.mark.req("SYS-MA-001")
def test_sys_ma_001_cross_track(measure):
    s, _ = run_nominal_detection()
    tr = s.tracks["TERN-1"]
    # Steady tracking: exclude the 500 m turn-settling zone at either end of each leg.
    steady = [e for _, e, d in tr.xte if d > 500]
    assert len(steady) > 5000
    assert max(steady) <= 50.0
    measure("max_xte_m_15mps_crosswind", max(steady))


def test_ma_001_crosswind_without_feedforward_fails():
    """Regression for finding F-3: proves the wind feed-forward is what closes SYS-MA-001."""
    s = sim1()
    s.autonomy["TERN-1"].wind_compensation = False
    s.set_wind(0, -15)
    s.run(1800)
    steady = [e for _, e, d in s.tracks["TERN-1"].xte if d > 500]
    assert max(steady) > 50.0


@pytest.mark.req("SYS-MA-002")
def test_sys_ma_002_lost_link_rally_then_rtl(measure):
    s = run_lost_link_permanent()
    ma = s.autonomy["TERN-1"]
    t_ll = s.first_mode_time("TERN-1", "LOST_LINK")
    last_hb = ma.c2.link_events[0][2]
    assert t_ll is not None
    delay = t_ll - last_hb
    assert 30.0 < delay <= 30.0 + 2 * s.dt + 1e-6  # enters just after the 30 s threshold
    # Reached the rally point, waited 120 s there, then returned to launch and landed.
    arrived = ma.bb.rally_arrived_t
    assert arrived is not None
    t_rtl = s.first_mode_time("TERN-1", "RTL", after=t_ll)
    assert t_rtl - arrived == pytest.approx(120.0, abs=0.2)
    assert ma.bb.rtl_latched == "LOST_LINK_TIMEOUT"
    assert s.first_mode_time("TERN-1", "LANDED") is not None
    measure("lost_link_trigger_s", delay)
    measure("rally_wait_s", t_rtl - arrived)


@pytest.mark.req("SYS-MA-003")
def test_sys_ma_003_link_recovery_hold(measure):
    s = run_lost_link_regained()
    modes = [(t, m, r) for t, m, r in s.modes("TERN-1")]
    seq = [m for _, m, _ in modes]
    i = seq.index("LOST_LINK")
    assert seq[i + 1] == "HOLD", seq
    t_hold, _, reason = modes[i + 1]
    assert reason == "LINK_REGAINED"
    assert 900 <= t_hold <= 906
    # Stays in HOLD (does not resume on its own) until the operator's RESUME at 1300 s.
    assert all(mode_at(s, "TERN-1", t) == "HOLD" for t in range(int(t_hold) + 1, 1300, 10))
    assert mode_at(s, "TERN-1", 1302) == "TRANSIT"
    measure("autonomous_resumes", 0)


@pytest.mark.req("SYS-MA-004")
def test_sys_ma_004_nav_degraded(measure):
    s = run_gnss_denied()
    ma = s.autonomy["TERN-1"]
    alarm = ma.nav_alarm_t
    assert alarm is not None and alarm > 1500
    # Error crossed 50 m -> search suspended and RTL in the same tick.
    t_rtl = s.first_mode_time("TERN-1", "RTL", after=1500)
    assert t_rtl == pytest.approx(alarm, abs=s.dt)
    assert ma.bb.rtl_latched == "NAV_DEGRADED"
    # RTL is latched: GNSS returns at 2100 s but the aircraft does not resume the search.
    assert all(mode_at(s, "TERN-1", t) in ("RTL", "LANDED") for t in range(int(t_rtl) + 1, 3400, 20))
    # Operator notified within 2 s (ModeChange received and alert raised at the GCS).
    alerts = [a for a in s.gcs.alerts if a.kind == "MODE" and "NAV_DEGRADED" in a.detail]
    assert alerts
    latency = alerts[0].t_alert - alarm
    assert latency <= 2.0
    measure("notify_latency_s", latency)


@pytest.mark.req("SYS-MA-005")
def test_sys_ma_005_low_energy_rtl(measure):
    s = run_low_energy()
    ma = s.autonomy["TERN-1"]
    t_rtl = s.first_mode_time("TERN-1", "RTL")
    assert t_rtl is not None and ma.bb.rtl_latched == "LOW_ENERGY"
    landed = s.first_mode_time("TERN-1", "LANDED")
    assert landed is not None
    reserve = ma.v.energy_wh / ma.v.p.usable_energy_wh
    # Rev C (CP-002): the 200 Wh floor means it lands with real reserve, not 31 Wh.
    assert ma.v.energy_wh > 150
    measure("energy_at_landing_wh", ma.v.energy_wh)
    measure("energy_at_landing_fraction", reserve)


@pytest.mark.req("SYS-MA-010")
def test_sys_ma_010_planned_link_loss(measure):
    """TERN-3's search extends beyond radio range. Rev B: it abandoned the search (F-2).
    Rev C: it flies the declared windows, finishes the search and lands, and the
    operator sees informational events rather than LINK_LOST alarms."""
    s = Simulation.from_plans([PLANS / "coastal_a-TERN-3.json"], seed=1, dt=0.2)
    ma = s.autonomy["TERN-3"]
    assert ma.plan.link_windows, "plan declares no windows"
    s.run(15500)
    seq = [m for _, m, _ in s.modes("TERN-3")]
    assert "LOST_LINK" not in seq
    assert seq[-2:] == ["RTL", "LANDED"]
    assert s.modes("TERN-3")[-2][2] == "NOMINAL"  # search completed, not aborted
    silences = [lo for _, lo, _ in s.gcs.fleet["TERN-3"].link_events if lo == "LOST"]
    assert len(silences) >= 10  # it really was out of contact, repeatedly
    assert not [a for a in s.gcs.alerts if a.kind == "LINK_LOST"]
    assert not ma._window_overrun
    # The timer still protects the aircraft: link goes down as it enters its first window
    # and never comes back. No contingency during the window; LOST_LINK 30 s after it ends.
    s2 = Simulation.from_plans([PLANS / "coastal_a-TERN-3.json"], seed=1, dt=0.2)
    ma2 = s2.autonomy["TERN-3"]
    while not ma2.in_planned_window:
        s2.step()
    s2.links["TERN-3"].outages.append((s2.t, 1e9))
    while ma2.in_planned_window:
        s2.step()
    window_end = ma2._silence_end_t
    s2.run(200)
    t_ll = s2.first_mode_time("TERN-3", "LOST_LINK")
    assert t_ll is not None and 30.0 < t_ll - window_end <= 30.6
    measure("planned_windows_flown", len(silences))
    measure("lost_link_alarms", 0)


@pytest.mark.req("SYS-MP-008")
def test_sys_mp_008_energy_prediction_matches_sim(measure):
    """Planner's wind-aware prediction vs. energy actually consumed in closed loop."""
    worst = 0.0
    for p in (PLANS.parent / "coastal_a_wind" / "coastal_a_wind-TERN-1.json", PLANS / "coastal_a-TERN-1.json"):
        s = Simulation.from_plans([p], seed=1, dt=0.2)
        ma = next(iter(s.autonomy.values()))
        s.set_wind(*ma.plan.forecast_wind)
        s.run(18000)
        assert ma.v.landed
        used = ma.v.p.usable_energy_wh - ma.v.energy_wh
        err = abs(ma.plan.predicted_energy_wh - used) / used
        assert err <= 0.05, f"{p.name}: predicted {ma.plan.predicted_energy_wh:.0f} Wh, used {used:.0f} Wh"
        worst = max(worst, err)
    measure("max_energy_prediction_error", worst)


@pytest.mark.req("SYS-MA-006")
def test_sys_ma_006_detection_orbit_and_report(measure):
    s, tgt = run_nominal_detection()
    ma = s.autonomy["TERN-1"]
    accepted = [d for d in ma.detection_log if d[3]]
    assert accepted, "target was not detected"
    t_det, pos, conf, _ = accepted[0]
    assert conf >= 0.8
    assert mode_at(s, "TERN-1", t_det + 0.01) == "CONFIRM"
    # The confidence gate: nothing below 0.8 is ever accepted.
    assert all(c >= 0.8 for _, _, c, ok in ma.detection_log if ok)
    # Report reaches the GCS within 2 s.
    t_rx = next(t for t, v, m in s.gcs.detections if v == "TERN-1")
    assert t_rx - t_det <= 2.0
    # Orbits the contact: after settling, the person never leaves the sensor swath
    # (half-width 300 m), even in a 15 m/s wind where the downwind side of the
    # orbit is turn-rate limited and the circle stretches.
    radii = [math.dist(smp.true, tgt) for smp in s.tracks["TERN-1"].samples if smp.t > t_det + 60]
    assert radii and max(radii) < 300 and min(radii) > 60
    measure("report_latency_s", t_rx - t_det)
    measure("orbit_radius_mean_m", sum(radii) / len(radii))


@pytest.mark.req("SYS-MA-007")
def test_sys_ma_007_geofence_all_modes(measure):
    runs = [run_nominal_detection()[0], run_lost_link_regained(), run_lost_link_permanent(),
            run_gnss_denied(), run_low_energy(), run_operator_commands(), run_three_aircraft()]
    worst = math.inf
    modes_seen = set()
    for s in runs:
        for vid, tr in s.tracks.items():
            assert not tr.nfz_incursion, f"{vid} entered a no-fly zone"
            worst = min(worst, tr.min_nfz_distance)
            modes_seen |= {m for _, m, _ in s.modes(vid)}
    assert {"TRANSIT", "SEARCH", "CONFIRM", "HOLD", "LOST_LINK", "RTL"} <= modes_seen
    assert worst > 0
    measure("min_true_distance_to_nfz_m", worst)


def test_geofence_deflects_course_into_zone():
    """Unit-level: a course pointed straight at a zone is deflected to a clear one."""
    from shapely.geometry import box

    from autonomy.geofence import Geofence
    g = Geofence([box(-500, 1000, 500, 2000)], margin_m=100)
    c, hit = g.filter((0, 0), math.pi / 2, 25.0, 5.0)  # due north at the zone 1 km away
    assert not hit  # 250 m horizon: not yet
    c, hit = g.filter((0, 800), math.pi / 2, 25.0, 5.0)
    assert hit and abs(c - math.pi / 2) >= math.radians(10)


@pytest.mark.req("SYS-MA-008")
def test_sys_ma_008_priority_order(measure):
    s = sim1()
    ma = s.autonomy["TERN-1"]
    # Inspection: the tree's arbitration order IS the requirement's order.
    names = [c.name for c in ma.root.children()]
    assert names == PRIORITY
    assert names[:6] == ["OPERATOR_ABORT", "LOW_ENERGY", "NAV_DEGRADED", "LOST_LINK", "OPERATOR_HOLD", "DETECTION"]

    # Test: with several triggers true at once, the highest-priority one wins.
    s.run(50)
    bb = ma.bb
    bb.detection = ma.v.est
    assert (ma.root.tick(bb), ma.root.active) == (Status.RUNNING, "DETECTION")
    bb.hold = True
    ma.root.tick(bb)
    assert ma.root.active == "OPERATOR_HOLD"
    ma.c2.last_ground_hb = s.t - 40  # 40 s without link
    ma.root.tick(bb)
    assert ma.root.active == "LOST_LINK"
    ma.v.est_err = 80
    ma.root.tick(bb)
    assert ma.root.active == "NAV_DEGRADED"
    ma.v.energy_wh = 1.0
    ma.root.tick(bb)
    assert ma.root.active == "LOW_ENERGY"
    bb.abort = True
    ma.root.tick(bb)
    assert ma.root.active == "OPERATOR_ABORT"
    measure("behaviors_in_priority_order", len(names))


@pytest.mark.req("SYS-MA-009")
def test_sys_ma_009_operator_override(measure):
    s = run_operator_commands()
    ma = s.autonomy["TERN-1"]
    assert mode_at(s, "TERN-1", 305) == "HOLD"
    assert mode_at(s, "TERN-1", 405) == "TRANSIT"
    assert mode_at(s, "TERN-1", 455) == "HOLD"  # GOTO
    goto = s._commands[2][3]
    near = [smp for smp in s.tracks["TERN-1"].samples if 1000 < smp.t < 1400]
    assert min(math.dist(smp.true, goto) for smp in near) < 300  # it got there, around the zone
    assert mode_at(s, "TERN-1", 1450) in ("TRANSIT", "SEARCH")
    assert mode_at(s, "TERN-1", 1505) == "RTL"
    assert ma.bb.abort
    assert mode_at(s, "TERN-1", 1605) == "RTL"  # RESUME cannot cancel ABORT
    acked = [tc for tc in s.gcs.commands if tc.status == "ACKED"]
    assert len(acked) == 6
    measure("commands_acknowledged", len(acked))


# ===================================================================== Ingest (ICD-002)
@pytest.mark.req("SYS-MP-007")
def test_sys_mp_007_plan_ingest(measure):
    for p in ALL:
        plan = planmod.load(p)
        assert plan.vehicle_id.startswith("TERN-")
        assert len(plan.waypoints) >= 2
    doc = json.loads(P1.read_text())
    for mutate in (
        lambda d: d.pop("rallyPoint"),
        lambda d: d["predicted"].__setitem__("energyFraction", 0.9),
        lambda d: d["waypoints"][0].__setitem__("legType", "LOITER"),
        lambda d: d.__setitem__("icd", "ICD-001"),
    ):
        bad = copy.deepcopy(doc)
        mutate(bad)
        with pytest.raises(planmod.PlanRejected):
            planmod.from_dict(bad)
    measure("plans_ingested", len(ALL))


# ===================================================================== Command and Control
@pytest.mark.req("SYS-C2-001")
def test_sys_c2_001_state_rate(measure):
    s = run_three_aircraft()
    worst = min(s.gcs.state_rate(v, t0, t0 + 10) for v in s.gcs.fleet for t0 in range(10, 890, 10))
    assert worst >= 1.0
    last = s.gcs.fleet["TERN-1"].last_state
    assert last.mode and last.energy_wh > 0 and last.link_quality == 1.0 and last.est_err > 0
    measure("min_state_rate_hz_per_10s_window", worst)


@pytest.mark.req("SYS-C2-002")
def test_sys_c2_002_link_loss_detection(measure):
    s = run_lost_link_regained()
    t_g, kind, last_hb = s.gcs.fleet["TERN-1"].link_events[0]
    assert kind == "LOST"
    ground = t_g - last_hb
    t_a, kind_a, last_a = s.autonomy["TERN-1"].c2.link_events[0]
    assert kind_a == "LOST"
    air = t_a - last_a
    assert ground <= 5.0 and air <= 5.0
    assert any(a.kind == "LINK_LOST" for a in s.gcs.alerts)
    measure("ground_detect_s", ground)
    measure("air_detect_s", air)


@pytest.mark.req("SYS-C2-003")
def test_sys_c2_003_command_retry(measure):
    s = run_lost_link_regained()
    tc = next(tc for tc in s.gcs.commands if tc.cmd.kind == "HOLD")
    assert tc.status == "FAILED"
    gaps = [b - a for a, b in zip(tc.sends, tc.sends[1:])]
    assert len(tc.sends) == 1 + 3
    assert all(g == pytest.approx(1.0, abs=s.dt) for g in gaps)
    assert tc.t_resolved - tc.sends[-1] == pytest.approx(1.0, abs=s.dt)
    assert any(a.kind == "COMMAND_FAILED" for a in s.gcs.alerts)
    # The failed HOLD must not execute late either.
    assert "OPERATOR" not in [r for _, m, r in s.modes("TERN-1") if m == "HOLD"]
    # Positive path: with the link up, a command is acknowledged on the first try.
    ok = next(tc for tc in s.gcs.commands if tc.cmd.kind == "RESUME")
    assert ok.status == "ACKED" and len(ok.sends) == 1
    measure("transmissions_before_failed", len(tc.sends))


@pytest.mark.req("SYS-C2-004")
def test_sys_c2_004_three_aircraft(measure):
    s = run_three_aircraft()
    assert set(s.gcs.fleet) == {"TERN-1", "TERN-2", "TERN-3"}
    assert all(tr.last_state is not None for tr in s.gcs.fleet.values())
    with pytest.raises(ValueError):
        c2mod.GroundC2(["TERN-1", "TERN-2", "TERN-3", "TERN-4"])
    measure("aircraft_supervised", len(s.gcs.fleet))


@pytest.mark.req("SYS-C2-005")
def test_sys_c2_005_alerting(measure):
    runs = [run_nominal_detection()[0], run_lost_link_permanent(), run_gnss_denied(), run_low_energy()]
    worst = 0.0
    kinds = set()
    for s in runs:
        for a in s.gcs.alerts:
            if a.kind in ("DETECTION", "MODE"):
                kinds.add(a.kind)
                worst = max(worst, a.t_alert - a.t_received)
    assert kinds == {"DETECTION", "MODE"}
    assert worst <= 2.0
    measure("max_alert_latency_s", worst)


@pytest.mark.req("SYS-C2-006")
def test_sys_c2_006_sequence_filtering(measure):
    f = c2mod.SeqFilter()
    msgs = [c2mod.Heartbeat("A", n, 0) for n in (1, 2, 2, 1, 3, 5, 4, 6)]
    assert [f.accept(m) for m in msgs] == [True, True, False, False, True, True, False, True]

    # Integration: a stale HOLD (old sequence number) replayed after a RESUME is ignored.
    s = sim1()
    s.schedule_command(200, "TERN-1", "HOLD")
    s.schedule_command(300, "TERN-1", "RESUME")
    s.run(320)
    assert mode_at(s, "TERN-1", 319) == "TRANSIT"
    hold_tx = next(tc for tc in s.gcs.commands if tc.cmd.kind == "HOLD")
    stale = c2mod.Command("GCS-1", 1, 200.0, "TERN-1", hold_tx.cmd.command_id, "HOLD")
    s.links["TERN-1"].inject(s.t, "up", stale)
    s.links["TERN-1"].inject(s.t, "up", stale)  # and a duplicate of it
    s.run(30)
    assert mode_at(s, "TERN-1", s.t) == "TRANSIT"
    discarded = s.autonomy["TERN-1"].c2.filter.discarded
    assert discarded >= 2
    measure("stale_messages_discarded", discarded)
