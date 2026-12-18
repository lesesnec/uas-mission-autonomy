"""WaypointGuidance (SYS-MA-001): lateral path following and orbiting."""
from __future__ import annotations

import math

XY = tuple[float, float]

LOOKAHEAD_M = 120.0  # path-following gain: larger is smoother, smaller is tighter


def cross_track(pos: XY, a: XY, b: XY) -> tuple[float, float, float]:
    """Return (signed cross-track error [+ = left of path], along-track distance, segment length)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return math.dist(pos, a), 0.0, 0.0
    ux, uy = dx / length, dy / length
    rx, ry = pos[0] - a[0], pos[1] - a[1]
    return ux * ry - uy * rx, ux * rx + uy * ry, length


def follow_segment(pos: XY, a: XY, b: XY) -> float:
    """Course command that converges onto the line a->b (lookahead-based guidance)."""
    e, _, _ = cross_track(pos, a, b)
    path = math.atan2(b[1] - a[1], b[0] - a[0])
    return path - math.atan2(e, LOOKAHEAD_M)


def orbit(pos: XY, centre: XY, radius: float) -> float:
    """Course command for a counter-clockwise orbit of ``centre``."""
    theta = math.atan2(pos[1] - centre[1], pos[0] - centre[0])
    d = math.dist(pos, centre)
    return theta + math.pi / 2 + math.atan2(d - radius, LOOKAHEAD_M)


class RouteFollower:
    """Follows a polyline; advances when within ``accept_m`` of the end of the current leg."""

    def __init__(self, points: list[XY], accept_m: float = 100.0, start_index: int = 1):
        self.points = points
        self.i = max(1, start_index)
        self.accept_m = accept_m

    @property
    def done(self) -> bool:
        return self.i >= len(self.points)

    @property
    def segment(self) -> tuple[XY, XY] | None:
        if self.done:
            return None
        return self.points[self.i - 1], self.points[self.i]

    def course(self, pos: XY) -> float | None:
        while not self.done:
            a, b = self.segment
            _, along, length = cross_track(pos, a, b)
            if length - along <= self.accept_m or math.dist(pos, b) <= self.accept_m:
                self.i += 1
                continue
            return follow_segment(pos, a, b)
        return None
