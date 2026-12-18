# uas-mission-autonomy

**Behavior-tree mission autonomy and a command-and-control (C2) link simulator for
a maritime search-and-rescue drone fleet. Fault scenarios (lost link, GNSS
jamming, low energy, operator override) test it against the system requirements.**

This is the third of three linked repositories. Together they take one mission
from concept to a verified design:

| Repo | What it is |
|---|---|
| [`sar-uas-mbse`](https://github.com/lesesnec/sar-uas-mbse) | CONOPS → requirements → SysML v2 architecture → interfaces → traceability |
| [`uas-mission-planner`](https://github.com/lesesnec/uas-mission-planner) | Mission Planning: multi-aircraft search plans (ICD-002 producer) |
| **`uas-mission-autonomy`** (this repo) | Mission Autonomy + C2: executes plans and handles contingencies (ICD-002 consumer, ICD-001) |

![Full mission](docs/img/full_mission_3_aircraft.png)

*Three aircraft fly a full coastal mission. TERN-3 (bottom) flies twenty planned
radio-silence windows beyond the 50 km range and still finishes its search.*

**[Design memo](docs/DESIGN_MEMO.md)**: a one-page summary of the problem, key decisions, alternatives I rejected, what I tested, and what I would do next.

**Headline results**
* **300 randomized fault-injection missions, 8 safety properties, 0 failures.**
  The campaign found a real geofence bug in strong wind before it was fixed
  ([campaign report](docs/campaign.md)).
* **17 of 24 system requirements verified here**, by closed-loop tests tagged
  with requirement IDs. The results feed the traceability matrix in `sar-uas-mbse`.
* **5 integration findings**: 4 fixed, 1 closed by a formal requirements
  change ([FINDINGS.md](docs/FINDINGS.md)).

## What it does

* **Mission Autonomy** ([`autonomy/executive.py`](autonomy/executive.py)): a
  reactive behavior tree whose root is a fixed-priority fallback. Its children
  are in exactly the order of requirement SYS-MA-008. Every course command from
  every behavior then passes through a predictive **geofence**, which therefore
  outranks all of them.

  ```
  Geofence filter
  └── Fallback
      ├── OPERATOR_ABORT  → RTL
      ├── LOW_ENERGY      → RTL          (energy ≤ return energy × 1.1 + 200 Wh, at observed power)
      ├── NAV_DEGRADED    → RTL          (est. position error > 50 m)
      ├── LOST_LINK       → rally point → RTL after 120 s   (suspended inside planned windows)
      ├── OPERATOR_HOLD   → loiter / GOTO
      ├── DETECTION       → orbit contact, report to C2
      ├── MISSION         → fly plan (TRANSIT / SEARCH)
      └── MISSION_COMPLETE→ RTL
  ```
* **Command and Control** ([`autonomy/c2.py`](autonomy/c2.py)): ICD-001
  messages, a lossy radio link (latency, drops, duplicates, range limit,
  outages), and per-sender sequence filtering. Ground C2 includes a fleet
  manager, link monitor, command manager (3 retries at 1 s, then FAILED) and
  alert manager.
* **Vehicle stand-in** ([`autonomy/vehicle.py`](autonomy/vehicle.py)):
  turn-rate-limited kinematics, wind, GNSS-denied dead reckoning with growing
  error, an energy model, and an EO/IR detector with false alarms.
* **Plan ingest** ([`autonomy/plan.py`](autonomy/plan.py)): loads plans from
  `uas-mission-planner`, validated against the shared ICD-002 v1.1 JSON Schema,
  including planned link-loss windows and the forecast wind.
* **Fault-injection campaign** ([`autonomy/campaign.py`](autonomy/campaign.py)):
  hundreds of missions, each with a random plan, random wind and a random mix
  of link outages, GNSS jamming, low energy and operator commands. Every run is
  checked against 8 safety properties ("oracles"). The pass rates are reported
  with Wilson 95 % confidence bounds, so "300/300" becomes a statement about
  failure rate, not just a count.

## Requirement verification

`tests/test_requirements.py` closes 17 of the 24 system requirements (all 10
Mission Autonomy, all 6 C2, plus the consumer side of SYS-MP-007). It also
cross-checks SYS-MP-008: the planner's wind-aware energy prediction must match
the energy actually used in simulation to within 5 %. Each test is
tagged `@pytest.mark.req("SYS-…")` and records measured values. Running
`pytest --evidence verification/results.json` exports them. The traceability
tool in `sar-uas-mbse` reads that file and marks each requirement VERIFIED or
FAILED.

| Requirement | Scenario | Measured |
|---|---|---|
| SYS-MA-001 cross-track ≤ 50 m | 15 m/s crosswind | 24 m |
| SYS-MA-010 fly planned silence windows | TERN-3 full mission | 20 windows flown, 0 false alarms |
| SYS-MP-008 energy prediction ≤ 5 % error | planner vs. simulator, with and without wind | 1.3 % worst case |
| SYS-MA-002 lost link → rally → RTL | permanent outage | trigger at 30.1 s, waits 120.0 s |
| SYS-MA-004 notify ≤ 2 s on nav degraded | GNSS jammed | 0.2 s |
| SYS-MA-007 never enter a no-fly zone | 7 runs covering every mode | closest approach 188 m |
| SYS-C2-002 lost link declared ≤ 5 s | outage | 4.0 s ground and air |

The exact numbers are in [`verification/results.json`](verification/results.json).

## What the simulation found

Integration runs and the campaign found **five design problems** that no
single component's tests would have caught. Details are in
[docs/FINDINGS.md](docs/FINDINGS.md).

| | Finding | Resolution |
|---|---|---|
| F-1 | Holding where the link came back: 274 operator alerts in one mission | Hold at the rally point: 7 alerts |
| F-2 | Planner's out-of-range legs contradicted the lost-link rule, so TERN-3 could never finish | Requirements rev C: planned link-loss windows across 3 requirements, the interface and both repos |
| F-3 | 15 m/s crosswind: 105 m cross-track error (limit 50 m) | Wind-triangle feed-forward: 24 m |
| F-4 | 10 % energy margin left 31 Wh at landing | Rev C: 200 Wh floor, now 231 Wh |
| F-5 | Geofence looked too short a distance ahead in strong tailwinds: 2/300 random missions entered a zone | Wind-aware geofence + loiter-safe rally points: 0/300 |

## Run it

```bash
pip install -r requirements.txt
pytest                                     # 31 tests, ~1 min
python -m autonomy.campaign --runs 300 --out docs/     # ~90 s on 4 cores
python -m autonomy scenarios/mt2_lost_link.yaml --out out/
python -m autonomy scenarios/full_mission_3_aircraft.yaml --out out/   # ~25 s
```

| Scenario | Mission thread |
|---|---|
| `mt1_nominal_detection.yaml` | MT-1 search, detection, orbit, operator resume (15 m/s crosswind) |
| `mt2_lost_link.yaml` | MT-2 permanent link loss |
| `mt3_gnss_denied.yaml` | MT-3 GNSS jamming mid-search |
| `mt4_low_energy.yaml` | MT-4 high power draw, energy-forced return |
| `mt5_operator_override.yaml` | MT-5 HOLD / RESUME / GOTO / ABORT |
| `full_mission_3_aircraft.yaml` | Whole fleet, end to end (shows F-2) |

## Scope and honesty notes

The vehicle model is a point mass. It is good enough to exercise decision
logic and timing, not to predict real flight performance. The scenario,
system name and numbers are notional and come from a student design study.
