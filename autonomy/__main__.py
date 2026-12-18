"""Run a scenario file:  python -m autonomy scenarios/mt2_lost_link.yaml --out out/"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from . import report, sim


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m autonomy")
    ap.add_argument("scenario", type=Path)
    ap.add_argument("--out", type=Path, default=Path("out"))
    args = ap.parse_args(argv)
    s, duration, d = sim.from_yaml(args.scenario)
    s.run(duration)
    print(f"# {d.get('name', args.scenario.stem)}: {d.get('description', '')}\n")
    print(report.summary(s))
    p = report.plot(s, f"{d.get('name', args.scenario.stem)}: {d.get('description', '')}",
                    args.out / f"{args.scenario.stem}.png")
    print(f"\nwrote {p}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
