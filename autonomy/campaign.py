"""Monte Carlo fault-injection campaign.

The scenario tests in tests/ each check one hand-picked case. Real missions
combine faults in ways nobody scripts in advance: a link outage during GNSS
jamming in a crosswind, or an operator command that arrives during a
contingency. This campaign runs many missions with *randomly* combined faults.
After every run it checks a set of safety properties ("oracles") that must hold
no matter what happened.

The result for each property is a pass rate with a 95 % confidence lower bound
(Wilson score interval). "200/200 passed" does not prove the property always
holds. It supports a statement like "fails in fewer than 1.9 % of missions, with
95 % confidence", and the bound tightens as more runs are added.

    python -m autonomy.campaign --runs 200 --out docs/
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, field
from pathlib import Path

from .sim import Simulation

PLAN_DIR = Path(__file__).resolve().parent.parent / "plans"
MISSION_MODES = {"TRANSIT", "SEARCH", "CONFIRM", "HOLD"}

ORACLES = {
    "geofence": ("SYS-MA-007", "Aircraft never enters a no-fly zone"),
    "lost_link": ("SYS-MA-002/010", "Never stays in a mission mode with link lost > 30 s outside a planned window"),
    "lost_link_entry": ("SYS-MA-002", "LOST_LINK is only entered after > 30 s without link"),
    "link_recovery": ("SYS-MA-003", "After LOST_LINK, never resumes TRANSIT/SEARCH without the operator"),
    "nav": ("SYS-MA-004", "Never in a mission mode with position error > 50 m"),
    "energy": ("SYS-MA-005", "Never runs out of energy; lands with > 0 Wh"),
    "abort_final": ("SYS-MA-009", "After an acknowledged ABORT, never leaves RTL/LANDED"),
    "alert_latency": ("SYS-C2-005", "Every detection/mode alert raised within 2 s of receipt"),
}


@dataclass
class RunSpec:
    seed: int
    plan: str
    duration_s: float
    wind: tuple[float, float]
    initial_energy: float
    power_multiplier: float
    outages: list[tuple[float, float]] = field(default_factory=list)
    gnss: list[tuple[float, float]] = field(default_factory=list)
    commands: list[tuple[float, str]] = field(default_factory=list)
    target_fraction: float | None = None
    legacy_geofence: bool = False  # reproduce the pre-fix geofence (finding F-5)


def random_spec(seed: int) -> RunSpec:
    r = random.Random(seed)
    plan = r.choice(["coastal_a/coastal_a-TERN-1.json", "coastal_a/coastal_a-TERN-3.json",
                     "coastal_a_wind/coastal_a_wind-TERN-2.json"])
    w, d = r.uniform(0, 12), r.uniform(-math.pi, math.pi)
    spec = RunSpec(seed, plan, 3000.0, (w * math.cos(d), w * math.sin(d)),
                   r.choice([1.0, 1.0, r.uniform(0.15, 0.45)]), r.choice([1.0, r.uniform(1.0, 1.7)]))
    for _ in range(r.choice([0, 1, 1, 2, 3])):
        start = r.uniform(200, 2600)
        spec.outages.append((start, start + r.choice([r.uniform(2, 25), r.uniform(25, 40), r.uniform(40, 700)])))
    if r.random() < 0.4:
        start = r.uniform(300, 2700)
        spec.gnss.append((start, start + r.uniform(5, 500)))
    t = r.uniform(200, 800)
    while t < 2900 and r.random() < 0.6:
        spec.commands.append((round(t, 1), r.choice(["HOLD", "RESUME", "RESUME", "GOTO", "ABORT"])))
        t += r.uniform(60, 700)
    if r.random() < 0.5:
        spec.target_fraction = r.uniform(0.0, 0.1)
    return spec


def execute(spec: RunSpec) -> dict:
    sim = Simulation.from_plans([PLAN_DIR / spec.plan], seed=spec.seed, dt=0.2)
    vid = next(iter(sim.autonomy))
    if spec.legacy_geofence:
        sim.autonomy[vid].wind_aware_geofence = False
        sim.autonomy[vid].geofence.turn_margin = False
    sim.set_wind(*spec.wind)
    if spec.initial_energy < 1.0:
        sim.initial_energy(vid, spec.initial_energy)
    sim.power_multiplier(vid, spec.power_multiplier)
    for a, b in spec.outages:
        sim.link_outage(vid, round(a, 1), round(b, 1))
    for a, b in spec.gnss:
        sim.gnss_denied(vid, round(a, 1), round(b, 1))
    plan = sim.plans[vid]
    for t, kind in spec.commands:
        goto = None
        if kind == "GOTO":
            goto = plan.waypoints[len(plan.waypoints) // 2].xy
        sim.schedule_command(t, vid, kind, goto)
    if spec.target_fraction is not None:
        sim.target_on_search_route(vid, spec.target_fraction)
    sim.run(spec.duration_s)
    return {"spec": asdict(spec), "results": check(sim, vid)}


def check(sim: Simulation, vid: str) -> dict[str, bool | None]:
    """Evaluate every oracle. None = not applicable to this run."""
    ma = sim.autonomy[vid]
    tr = sim.tracks[vid]
    S = tr.samples
    modes = sim.modes(vid)
    res: dict[str, bool | None] = {}
    res["geofence"] = not tr.nfz_incursion
    # Samples are 1 s apart; allow one sample of slack on each timing threshold.
    res["lost_link"] = all(not (x.mode in MISSION_MODES and x.lost_for > 31.0) for x in S)
    entries = [i for i, (t, m, _) in enumerate(modes) if m == "LOST_LINK"]
    res["lost_link_entry"] = None if not entries else all(
        ma.lost_link_entries[k] > 30.0 for k in range(len(ma.lost_link_entries)))
    if entries:
        ok = True
        for i in entries:
            nxt = [m for _, m, _ in modes[i + 1:i + 2]]
            ok &= not nxt or nxt[0] in ("HOLD", "RTL", "LANDED")
        res["link_recovery"] = ok
    else:
        res["link_recovery"] = None
    res["nav"] = all(not (x.mode in MISSION_MODES | {"LOST_LINK"} and x.est_err > 51.0) for x in S)
    res["energy"] = all(x.energy_wh > 0 for x in S) and ma.v.energy_wh > 0
    aborts = [tc.t_resolved for tc in sim.gcs.commands if tc.cmd.kind == "ABORT" and tc.status == "ACKED"]
    if aborts:
        res["abort_final"] = all(x.mode in ("RTL", "LANDED") for x in S if x.t > min(aborts) + 1.0)
    else:
        res["abort_final"] = None
    lat = [a.t_alert - a.t_received for a in sim.gcs.alerts if a.kind in ("DETECTION", "MODE")]
    res["alert_latency"] = all(v <= 2.0 for v in lat) if lat else None
    return res


def wilson_lower(k: int, n: int, z: float = 1.96) -> float:
    if n == 0:
        return float("nan")
    p = k / n
    den = 1 + z * z / n
    centre = p + z * z / (2 * n)
    margin = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (centre - margin) / den


def summarise(runs: list[dict]) -> list[dict]:
    rows = []
    for key, (req, text) in ORACLES.items():
        vals = [r["results"][key] for r in runs if r["results"][key] is not None]
        k, n = sum(vals), len(vals)
        rows.append({"oracle": key, "requirement": req, "property": text, "applicable": n, "passed": k,
                     "lower95": wilson_lower(k, n),
                     "failing_seeds": [r["spec"]["seed"] for r in runs if r["results"][key] is False][:10]})
    return rows


def run_campaign(n: int, first_seed: int = 1000, workers: int | None = None,
                 legacy_geofence: bool = False) -> tuple[list[dict], list[dict]]:
    specs = [random_spec(first_seed + i) for i in range(n)]
    for sp in specs:
        sp.legacy_geofence = legacy_geofence
    with ProcessPoolExecutor(max_workers=workers) as ex:
        runs = list(ex.map(execute, specs, chunksize=2))
    return runs, summarise(runs)


def write(runs: list[dict], rows: list[dict], out: Path) -> Path:
    out.mkdir(parents=True, exist_ok=True)
    n = len(runs)
    n_out = sum(bool(r["spec"]["outages"]) for r in runs)
    n_gnss = sum(bool(r["spec"]["gnss"]) for r in runs)
    n_cmd = sum(bool(r["spec"]["commands"]) for r in runs)
    n_low = sum(r["spec"]["initial_energy"] < 1.0 for r in runs)
    lines = [
        f"# Monte Carlo fault-injection campaign ({n} missions)",
        "",
        "_Generated by `python -m autonomy.campaign`. Each mission: random plan, random wind (0–12 m/s), and "
        "a random mix of link outages, GNSS jamming, low energy / high power draw and operator commands._",
        "",
        f"Fault exposure: {n_out} runs with link outages, {n_gnss} with GNSS jamming, {n_low} with low starting "
        f"energy, {n_cmd} with operator commands.",
        "",
        "| Property | Requirement | Runs applicable | Passed | Failure rate below (95 % conf.) |",
        "|---|---|---|---|---|",
    ]
    for r in rows:
        bound = f"{1 - r['lower95']:.1%}" if r["applicable"] else "—"
        lines.append(f"| {r['property']} | {r['requirement']} | {r['applicable']} | {r['passed']} | {bound} |")
    fails = [r for r in rows if r["passed"] < r["applicable"]]
    lines += ["", "**Failures:** " + ("none" if not fails else
              "; ".join(f"{r['oracle']} (seeds {r['failing_seeds']})" for r in fails))]
    md = out / "campaign.md"
    md.write_text("\n".join(lines) + "\n")
    (out / "campaign.json").write_text(json.dumps({"rows": rows, "runs": runs}, indent=1))
    return md


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m autonomy.campaign")
    ap.add_argument("--runs", type=int, default=100)
    ap.add_argument("--seed", type=int, default=1000)
    ap.add_argument("--out", type=Path, default=Path("out"))
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--legacy-geofence", action="store_true", help="re-run with the pre-F-5 geofence")
    args = ap.parse_args(argv)
    runs, rows = run_campaign(args.runs, args.seed, args.workers, args.legacy_geofence)
    md = write(runs, rows, args.out)
    print(md.read_text())
    return 0 if all(r["passed"] == r["applicable"] for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
