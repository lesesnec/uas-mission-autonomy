"""Unit tests for autonomy building blocks."""
import math

import pytest

from autonomy import guidance
from autonomy.bt import Action, Condition, Fallback, Guard, Sequence, Status
from autonomy.c2 import GroundC2
from autonomy.geofence import Router
from autonomy.vehicle import Vehicle, VehicleParams
from shapely.geometry import LineString, box


def test_sequence_stops_at_first_failure():
    calls = []
    seq = Sequence("s", [Action("a", lambda bb: calls.append("a") or Status.SUCCESS),
                         Condition("c", lambda bb: False),
                         Action("b", lambda bb: calls.append("b") or Status.SUCCESS)])
    assert seq.tick(None) is Status.FAILURE
    assert calls == ["a"]


def test_fallback_is_reactive_and_reports_active_child():
    flag = {"hi": False}
    fb = Fallback("root", [Guard("HIGH", lambda bb: flag["hi"], lambda bb: Status.RUNNING),
                           Guard("LOW", lambda bb: True, lambda bb: Status.RUNNING)])
    fb.tick(None)
    assert fb.active == "LOW"
    flag["hi"] = True
    fb.tick(None)
    assert fb.active == "HIGH"  # preempts on the very next tick
    assert "Guard(HIGH)" in fb.describe()


def test_cross_track_sign_and_along():
    e, along, length = guidance.cross_track((5, 2), (0, 0), (10, 0))
    assert (e, along, length) == (2, 5, 10)
    e, _, _ = guidance.cross_track((5, -3), (0, 0), (10, 0))
    assert e == -3


def test_follow_segment_steers_back_toward_line():
    c = guidance.follow_segment((0, 100), (0, 0), (1000, 0))  # left of an eastbound line
    assert -math.pi / 2 < c < 0  # turns right (south-east)


def test_route_follower_advances():
    f = guidance.RouteFollower([(0, 0), (1000, 0), (1000, 1000)], accept_m=50)
    assert f.course((990, 0)) is not None and f.i == 2
    assert f.course((1000, 990)) is None and f.done


def test_vehicle_turn_rate_limited():
    v = Vehicle("T", VehicleParams(turbulence_deg=0))
    h0 = v.heading
    v.step(1.0, h0 + math.pi)
    assert abs(v.heading - h0) == pytest.approx(math.radians(15))


def test_gnss_denial_grows_reported_error():
    v = Vehicle("T", VehicleParams(turbulence_deg=0))
    v.set_gnss(False)
    for _ in range(100):
        v.step(0.1, v.heading)
    assert v.est_err == pytest.approx(5 + 2.0 * 10)
    assert math.dist(v.est, v.pos) > 5  # estimate has drifted from truth
    v.set_gnss(True)
    assert v.est_err == 5


def test_router_avoids_zone():
    zone = box(-1000, -1000, 1000, 1000)
    r = Router([zone], 200)
    path = r.route((-5000, 0), (5000, 0))
    assert LineString(path).distance(zone) >= 200


def test_command_ids_unique_and_seq_increasing():
    g = GroundC2(["TERN-1"])
    a = g.command(0, "TERN-1", "HOLD")
    b = g.command(0, "TERN-1", "RESUME")
    assert a.cmd.command_id != b.cmd.command_id
    out = g.update(0.0)["TERN-1"]
    seqs = [m.seq for m in out]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
