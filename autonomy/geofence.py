"""GeofenceMonitor (SYS-MA-007) and onboard contingency routing.

Two layers:
  1. ``Router`` plans contingency routes (rally point, return to launch, operator
     GOTO) around no-fly zones using the same 200 m buffer as the ground planner.
  2. ``Geofence`` is the last line of defence. Every course command from every
     behavior is projected ahead. If the projection would enter a zone inflated by
     an in-flight margin plus the current navigation uncertainty, the course is
     deflected to the nearest clear heading.

Layer 2 has no knowledge of which behavior is running, which is why it can sit
above everything else in the arbitration order (SYS-MA-008).
"""
from __future__ import annotations

import heapq
import math

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from shapely.prepared import prep

XY = tuple[float, float]


class Router:
    """Visibility-graph shortest path around buffered polygons (onboard copy).

    Onboard software intentionally does not import the ground planner: it has a
    different assurance level and must work when the ground segment is unreachable.
    """

    def __init__(self, zones: list[Polygon], buffer_m: float):
        self.zones = zones
        self.keepout = unary_union([z.buffer(buffer_m + 5, quad_segs=4) for z in zones]) if zones else None
        self._prep = prep(self.keepout) if self.keepout is not None else None
        self.nodes: list[XY] = []
        if self.keepout is not None:
            node_poly = self.keepout.buffer(5, quad_segs=2)
            for g in getattr(node_poly, "geoms", [node_poly]):
                self.nodes.extend(list(g.exterior.coords)[:-1])
        # Obstacle-vertex visibility never changes in flight, so it is built once;
        # only edges touching the start/goal are checked per query.
        self._adj: list[list[tuple[int, float]]] | None = None

    def _clear(self, a: XY, b: XY) -> bool:
        return self._prep is None or not self._prep.intersects(LineString([a, b]))

    def _adjacency(self) -> list[list[tuple[int, float]]]:
        """Static visibility graph among obstacle vertices (computed once, on first use)."""
        if self._adj is None:
            m = len(self.nodes)
            self._adj = [[] for _ in range(m)]
            for i in range(m):
                for j in range(i + 1, m):
                    if self._clear(self.nodes[i], self.nodes[j]):
                        d = math.dist(self.nodes[i], self.nodes[j])
                        self._adj[i].append((j, d))
                        self._adj[j].append((i, d))
        return self._adj

    def route(self, start: XY, goal: XY) -> list[XY]:
        if self._clear(start, goal):
            return [start, goal]
        adj = self._adjacency()
        m = len(self.nodes)
        start_inside = self._prep.intersects(Point(start))
        # Node indices: 0..m-1 obstacle vertices, m = start, m+1 = goal.
        S, G = m, m + 1
        from_start = [(i, math.dist(start, p)) for i, p in enumerate(self.nodes)
                      if start_inside or self._clear(start, p)]
        to_goal = {i: math.dist(p, goal) for i, p in enumerate(self.nodes) if self._clear(p, goal)}
        dist = {S: 0.0}
        prev: dict[int, int] = {}
        pq = [(0.0, S)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == G:
                break
            if d > dist.get(u, math.inf):
                continue
            if u == S:
                nbrs = from_start
            else:
                nbrs = list(adj[u]) + ([(G, to_goal[u])] if u in to_goal else [])
            for v, w in nbrs:
                nd = d + w
                if nd < dist.get(v, math.inf):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(pq, (nd, v))
        if G not in dist:
            return [start, goal]  # geofence layer will still protect the aircraft
        path, u = [goal], G
        while u != S:
            u = prev[u]
            path.append(start if u == S else self.nodes[u])
        return list(reversed(path))


class Geofence:
    def __init__(self, zones: list[Polygon], margin_m: float = 100.0, horizon_s: float = 10.0):
        self.zones = zones
        self.margin_m = margin_m
        self.horizon_s = horizon_s
        self.union = unary_union(zones) if zones else None
        self.interventions = 0
        self.turn_margin = True

    def _violates(self, pos: XY, course: float, reach: float, inflate: float) -> bool:
        end = (pos[0] + reach * math.cos(course), pos[1] + reach * math.sin(course))
        return LineString([pos, end]).distance(self.union) < inflate

    def filter(self, pos: XY, course: float, speed: float, pos_error: float) -> tuple[float, bool]:
        """Return a safe course and whether the geofence had to intervene."""
        if self.union is None:
            return course, False
        # Margin grows with the turn radius at this ground speed (15 deg/s turn rate).
        turn_radius = speed / math.radians(15)
        inflate = self.margin_m + pos_error + (max(0.0, turn_radius - 95.0) if self.turn_margin else 0.0)
        reach = speed * self.horizon_s
        if not self._violates(pos, course, reach, inflate):
            return course, False
        self.interventions += 1
        for k in range(1, 19):
            for sgn in (1, -1):
                c = course + sgn * math.radians(10 * k)
                if not self._violates(pos, c, reach, inflate):
                    return c, True
        # Boxed in: head directly away from the nearest zone.
        near = self.union.boundary.interpolate(self.union.boundary.project(Point(pos)))
        return math.atan2(pos[1] - near.y, pos[0] - near.x), True
