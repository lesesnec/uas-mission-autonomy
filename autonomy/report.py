"""Plots and text summary for a finished simulation run."""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from shapely.geometry import Polygon  # noqa: E402

from .sim import Simulation  # noqa: E402

MODE_COLORS = {
    "PREFLIGHT": "#bbbbbb", "TRANSIT": "#7f7f7f", "SEARCH": "#1f77b4", "CONFIRM": "#2ca02c",
    "HOLD": "#ff7f0e", "LOST_LINK": "#9467bd", "RTL": "#d62728", "LANDED": "#000000",
}
MODES = list(MODE_COLORS)


def plot(sim: Simulation, title: str, path: Path) -> Path:
    vids = list(sim.autonomy)
    fig = plt.figure(figsize=(13, 7.5))
    gs = fig.add_gridspec(len(vids) + 1, 2, width_ratios=[1.05, 1], height_ratios=[1] * len(vids) + [0.9])
    ax = fig.add_subplot(gs[:, 0])

    plan = next(iter(sim.plans.values()))
    for z in plan.no_fly_zones:
        xs, ys = Polygon(z).exterior.xy
        ax.fill([x / 1000 for x in xs], [y / 1000 for y in ys], color="#d62728", alpha=0.35, lw=0)
    for vid, p in sim.plans.items():
        ax.plot([w.xy[0] / 1000 for w in p.waypoints], [w.xy[1] / 1000 for w in p.waypoints],
                color="#cccccc", lw=0.5, zorder=0)
        ax.plot(p.rally[0] / 1000, p.rally[1] / 1000, "*", ms=12, color="#9467bd", mec="k", zorder=5)
    for vid, tr in sim.tracks.items():
        s = tr.samples
        for a, b in zip(s[:-1], s[1:]):
            ax.plot([a.true[0] / 1000, b.true[0] / 1000], [a.true[1] / 1000, b.true[1] / 1000],
                    color=MODE_COLORS[b.mode], lw=1.6)
    for t in sim.targets:
        ax.plot(t[0] / 1000, t[1] / 1000, "o", ms=8, mfc="none", mec="#2ca02c", mew=2)
    ax.plot(0, 0, "^", ms=11, color="k")
    from matplotlib.patches import Circle
    ax.add_patch(Circle((0, 0), plan.link_range_m / 1000, fill=False, ls="-.", color="gray"))
    for m, c in MODE_COLORS.items():
        ax.plot([], [], color=c, lw=3, label=m)
    ax.plot([], [], "*", color="#9467bd", mec="k", ms=10, ls="", label="rally point")
    ax.plot([], [], "o", mfc="none", mec="#2ca02c", mew=2, ls="", label="person in water")
    ax.legend(fontsize=7, loc="lower left", ncol=2)
    xs = [w.xy[0] for p in sim.plans.values() for w in p.waypoints] + [0]
    ys = [w.xy[1] for p in sim.plans.values() for w in p.waypoints] + [0]
    for tr in sim.tracks.values():
        xs += [x.true[0] for x in tr.samples]
        ys += [x.true[1] for x in tr.samples]
    ax.set_xlim(min(xs) / 1000 - 6, max(xs) / 1000 + 6)
    ax.set_ylim(min(ys) / 1000 - 4, max(ys) / 1000 + 3)
    ax.set_aspect("equal")
    ax.set_xlabel("East (km)")
    ax.set_ylabel("North (km)")
    ax.grid(alpha=0.25)
    ax.set_title("True track, coloured by autonomy mode", fontsize=10)

    for i, vid in enumerate(vids):
        a2 = fig.add_subplot(gs[i, 1])
        s = sim.tracks[vid].samples
        a2.step([x.t for x in s], [MODES.index(x.mode) for x in s], where="post", color="k", lw=1)
        a2.set_yticks(range(len(MODES)))
        a2.set_yticklabels(MODES, fontsize=6)
        a2.set_ylim(-0.5, len(MODES) - 0.5)
        a2.set_title(vid, fontsize=8, loc="left")
        a2.grid(alpha=0.25)
        for lt, lo, last_hb in sim.gcs.fleet[vid].link_events:
            a2.axvline(lt, color="#9467bd" if lo == "LOST" else "#2ca02c", ls=":", lw=1)
    a3 = fig.add_subplot(gs[-1, 1])
    for vid in vids:
        s = sim.tracks[vid].samples
        a3.plot([x.t for x in s], [x.energy_wh for x in s], label=f"{vid} energy (Wh)")
    a3.set_xlabel("time (s)")
    a3.legend(fontsize=7)
    a3.grid(alpha=0.25)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def summary(sim: Simulation) -> str:
    lines = []
    for vid, ma in sim.autonomy.items():
        lines.append(f"{vid}: " + " -> ".join(f"{m}@{t:.0f}s" for t, m, _ in ma.mode_log))
        tr = sim.tracks[vid]
        lines.append(f"    energy left {ma.v.energy_wh:.0f} Wh, min distance to no-fly zone "
                     f"{tr.min_nfz_distance:.0f} m, geofence interventions {ma.geofence.interventions}")
    lines.append("GCS alerts:")
    for a in sim.gcs.alerts:
        lines.append(f"  t={a.t_alert:7.1f}s {a.vehicle:7} {a.kind:15} {a.detail}")
    lines.append("Commands:")
    for tc in sim.gcs.commands:
        lines.append(f"  {tc.cmd.kind:6} -> {tc.cmd.target} at {tc.first_sent:.0f}s: {tc.status} after {len(tc.sends)} tx")
    return "\n".join(lines)
