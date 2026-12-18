"""Command and Control (ICD-001): messages, simulated radio link, air and ground C2.

Ground C2 components map 1:1 onto the SysML model in sar-uas-mbse:
    FleetManager   - latest state per aircraft, report-rate tracking   (SYS-C2-001, -004)
    LinkMonitor    - heartbeat timeout + sequence filtering            (SYS-C2-002, -006)
    CommandManager - ack tracking, 3 retries at 1 s, then FAILED       (SYS-C2-003)
    AlertManager   - operator alerts for detections and contingencies  (SYS-C2-005)
"""
from __future__ import annotations

import itertools
import math
import random
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Callable

XY = tuple[float, float]

HEARTBEAT_PERIOD_S = 1.0
STATE_PERIOD_S = 0.5  # 2 Hz on the wire so >= 1 Hz survives ~10 % packet loss (SYS-C2-001)
LINK_TIMEOUT_S = 4.0  # 4 missed heartbeats; requirement is <= 5 s (SYS-C2-002)
CMD_RETRY_PERIOD_S = 1.0
CMD_MAX_RETRIES = 3

CONTINGENCY_MODES = {"LOST_LINK", "RTL", "HOLD"}


# --------------------------------------------------------------------------- messages
@dataclass
class Message:
    sender: str
    seq: int
    t: float  # sender timestamp


@dataclass
class Heartbeat(Message):
    pass


@dataclass
class StateReport(Message):
    pos: XY
    mode: str
    energy_wh: float
    link_quality: float
    est_err: float
    planned_silence: bool = False  # inside a planned link-loss window (SYS-MA-010)
    silence_remaining_s: float = 0.0


@dataclass
class Command(Message):
    target: str
    command_id: int
    kind: str  # ABORT | HOLD | RESUME | GOTO
    goto: XY | None = None


@dataclass
class CommandAck(Message):
    command_id: int
    accepted: bool


@dataclass
class ModeChange(Message):
    from_mode: str
    to_mode: str
    reason: str


@dataclass
class DetectionReport(Message):
    pos: XY
    confidence: float


# --------------------------------------------------------------------------- link
@dataclass
class LinkConfig:
    latency_s: float = 0.15
    drop_prob: float = 0.02
    dup_prob: float = 0.0
    jitter_s: float = 0.0  # extra random delay; >0 allows reordering
    range_m: float = 50_000.0


class Link:
    """Bidirectional simulated datalink for one aircraft."""

    def __init__(self, cfg: LinkConfig, rng: random.Random):
        self.cfg = cfg
        self.rng = rng
        self.outages: list[tuple[float, float]] = []
        self._q: list[tuple[float, int, str, Message]] = []
        self._tie = itertools.count()
        self.sent = 0
        self.dropped = 0

    def up(self, t: float, distance_m: float) -> bool:
        if distance_m > self.cfg.range_m:
            return False
        return not any(a <= t < b for a, b in self.outages)

    def send(self, t: float, distance_m: float, direction: str, msg: Message) -> None:
        self.sent += 1
        if not self.up(t, distance_m) or self.rng.random() < self.cfg.drop_prob:
            self.dropped += 1
            return
        copies = 2 if self.rng.random() < self.cfg.dup_prob else 1
        for _ in range(copies):
            delay = self.cfg.latency_s + self.rng.uniform(0, self.cfg.jitter_s)
            self._q.append((t + delay, next(self._tie), direction, msg))

    def inject(self, t_arrive: float, direction: str, msg: Message) -> None:
        """Test hook: deliver an arbitrary (possibly stale) message."""
        self._q.append((t_arrive, next(self._tie), direction, msg))

    def deliver(self, t: float, direction: str) -> list[Message]:
        due = sorted([m for m in self._q if m[0] <= t and m[2] == direction])
        self._q = [m for m in self._q if not (m[0] <= t and m[2] == direction)]
        return [m[3] for m in due]


class SeqFilter:
    """Per-sender monotonic sequence filter (SYS-C2-006)."""

    def __init__(self):
        self.last: dict[str, int] = {}
        self.discarded = 0

    def accept(self, msg: Message) -> bool:
        if msg.seq <= self.last.get(msg.sender, -1):
            self.discarded += 1
            return False
        self.last[msg.sender] = msg.seq
        return True


# --------------------------------------------------------------------------- air side
class AirC2:
    def __init__(self, vid: str):
        self.vid = vid
        self._seq = itertools.count(1)
        self.filter = SeqFilter()
        self.last_ground_hb: float = 0.0
        self.link_ok = True
        self._next_hb = 0.0
        self._next_state = 0.0
        self.inbox: list[Command] = []
        self.outbox: list[Message] = []
        self.link_events: list[tuple[float, str, float]] = []  # (t, OK|LOST, last heartbeat)

    def seq(self) -> int:
        return next(self._seq)

    def receive(self, t: float, msgs: list[Message]) -> None:
        for m in msgs:
            if not self.filter.accept(m):
                continue
            if isinstance(m, Heartbeat):
                self.last_ground_hb = t
            elif isinstance(m, Command) and m.target == self.vid:
                self.inbox.append(m)
                self.outbox.append(CommandAck(self.vid, self.seq(), t, m.command_id, True))

    def update(self, t: float) -> None:
        ok = (t - self.last_ground_hb) < LINK_TIMEOUT_S
        if ok != self.link_ok:
            self.link_events.append((t, "OK" if ok else "LOST", self.last_ground_hb))
        self.link_ok = ok

    def link_lost_for(self, t: float) -> float:
        return max(0.0, t - self.last_ground_hb)

    def periodic(self, t: float, state: Callable[[], StateReport]) -> list[Message]:
        out = self.outbox
        self.outbox = []
        if t + 1e-9 >= self._next_hb:
            out.append(Heartbeat(self.vid, self.seq(), t))
            self._next_hb += HEARTBEAT_PERIOD_S
        if t + 1e-9 >= self._next_state:
            out.append(state())
            self._next_state += STATE_PERIOD_S
        return out


# --------------------------------------------------------------------------- ground side
@dataclass
class Alert:
    t_event: float  # aircraft timestamp of the triggering message
    t_received: float
    t_alert: float
    vehicle: str
    kind: str
    detail: str


@dataclass
class TrackedCommand:
    cmd: Command
    first_sent: float
    sends: list[float] = field(default_factory=list)
    status: str = "PENDING"  # PENDING | ACKED | FAILED
    t_resolved: float | None = None


@dataclass
class VehicleTrack:
    last_state: StateReport | None = None
    last_hb: float = 0.0
    link: str = "OK"
    state_rx_times: list[float] = field(default_factory=list)
    link_events: list[tuple[float, str, float]] = field(default_factory=list)  # (t, OK|LOST, last_hb)
    silence_deadline: float | None = None


class GroundC2:
    def __init__(self, vehicles: list[str], sender: str = "GCS-1"):
        if len(vehicles) > 3:
            raise ValueError("GCS supports at most 3 aircraft (SYS-C2-004)")
        self.sender = sender
        self._seq = itertools.count(1)
        self._cmd_ids = itertools.count(1)
        self.filter = SeqFilter()
        self.fleet = {v: VehicleTrack() for v in vehicles}
        self.commands: list[TrackedCommand] = []
        self.alerts: list[Alert] = []
        self.detections: list[tuple[float, str, DetectionReport]] = []
        self.events: list[tuple[float, str, str]] = []  # informational, not operator alerts
        self._next_hb = 0.0
        self._out: dict[str, list[Message]] = defaultdict(list)

    def seq(self) -> int:
        return next(self._seq)

    # ---------------------------------------------------- operator API
    def command(self, t: float, vehicle: str, kind: str, goto: XY | None = None) -> TrackedCommand:
        cmd = Command(self.sender, 0, t, vehicle, next(self._cmd_ids), kind, goto)
        tc = TrackedCommand(cmd, t)
        self.commands.append(tc)
        self._send_cmd(t, tc)
        return tc

    def _send_cmd(self, t: float, tc: TrackedCommand) -> None:
        c = tc.cmd
        # Each transmission gets a fresh sequence number; command_id identifies the command.
        self._out[c.target].append(Command(self.sender, self.seq(), t, c.target, c.command_id, c.kind, c.goto))
        tc.sends.append(t)

    def _alert(self, t: float, vehicle: str, kind: str, detail: str, t_event: float, t_rx: float) -> None:
        self.alerts.append(Alert(t_event, t_rx, t, vehicle, kind, detail))

    # ---------------------------------------------------- receive
    def receive(self, t: float, vehicle: str, msgs: list[Message]) -> None:
        tr = self.fleet[vehicle]
        for m in msgs:
            if not self.filter.accept(m):
                continue
            if isinstance(m, Heartbeat):
                tr.last_hb = t
            elif isinstance(m, StateReport):
                tr.last_state = m
                tr.state_rx_times.append(t)
            elif isinstance(m, CommandAck):
                for tc in self.commands:
                    if tc.cmd.command_id == m.command_id and tc.status == "PENDING":
                        tc.status, tc.t_resolved = "ACKED", t
            elif isinstance(m, ModeChange):
                if m.to_mode in CONTINGENCY_MODES or m.reason != "NOMINAL":
                    self._alert(t, vehicle, "MODE", f"{m.from_mode}->{m.to_mode} ({m.reason})", m.t, t)
            elif isinstance(m, DetectionReport):
                self.detections.append((t, vehicle, m))
                self._alert(t, vehicle, "DETECTION", f"conf {m.confidence:.2f}", m.t, t)

    # ---------------------------------------------------- periodic
    def update(self, t: float) -> dict[str, list[Message]]:
        for v, tr in self.fleet.items():
            lost = (t - tr.last_hb) >= LINK_TIMEOUT_S
            st = tr.last_state
            planned = st is not None and st.planned_silence
            if lost and tr.link == "OK":
                tr.link = "LOST"
                tr.link_events.append((t, "LOST", tr.last_hb))
                if planned:
                    # Expected: the aircraft announced a planned window. Inform, don't alarm,
                    # unless it stays silent 30 s past the end it announced (HAZ-06).
                    tr.silence_deadline = st.t + st.silence_remaining_s + 30.0
                    self.events.append((t, v, f"planned silence, expect contact by t={tr.silence_deadline:.0f}s"))
                else:
                    tr.silence_deadline = None
                    self._alert(t, v, "LINK_LOST", f"no heartbeat for {t - tr.last_hb:.1f} s", tr.last_hb, t)
            elif lost and tr.silence_deadline is not None and t > tr.silence_deadline:
                self._alert(t, v, "LINK_LOST", "planned silence overran", tr.last_hb, t)
                tr.silence_deadline = None
            elif not lost and tr.link == "LOST":
                tr.link = "OK"
                tr.link_events.append((t, "OK", tr.last_hb))
                if tr.silence_deadline is not None:
                    self.events.append((t, v, "contact regained after planned silence"))
                    tr.silence_deadline = None
                else:
                    self._alert(t, v, "LINK_OK", "heartbeat resumed", tr.last_hb, t)

        for tc in self.commands:
            if tc.status != "PENDING":
                continue
            if t - tc.sends[-1] >= CMD_RETRY_PERIOD_S - 1e-9:
                if len(tc.sends) <= CMD_MAX_RETRIES:
                    self._send_cmd(t, tc)
                else:
                    tc.status, tc.t_resolved = "FAILED", t
                    self._alert(t, tc.cmd.target, "COMMAND_FAILED",
                                f"{tc.cmd.kind} #{tc.cmd.command_id} not acknowledged", tc.first_sent, t)

        if t + 1e-9 >= self._next_hb:
            for v in self.fleet:
                self._out[v].append(Heartbeat(self.sender, self.seq(), t))
            self._next_hb += HEARTBEAT_PERIOD_S
        out, self._out = self._out, defaultdict(list)
        return out

    def state_rate(self, vehicle: str, t0: float, t1: float) -> float:
        n = sum(t0 <= x < t1 for x in self.fleet[vehicle].state_rx_times)
        return n / (t1 - t0)


def distance(a: XY, b: XY) -> float:
    return math.dist(a, b)
