# Design Memo: Mission Autonomy and C2 for a SAR Drone Fleet

Author: Christiane Lesesne · December 2026

## 1. Problem

Once a drone launches, it has to fly its search plan and react safely when things go wrong: the radio link drops, GPS is jammed, the battery runs low, the wind picks up, or the operator sends a new command. Its behavior in those moments has to be predictable, because an operator who can't tell what the aircraft will do can't supervise it safely. This repo is the Mission Autonomy and Command & Control (C2) functions from the system design in [`sar-uas-mbse`](https://github.com/lesesnec/sar-uas-mbse). It verifies 17 of the 24 system requirements in closed-loop simulation.

## 2. Key decisions

- **A behavior tree with a fixed priority order.** The root is a fallback whose children are in exactly the order requirement SYS-MA-008 specifies: operator abort, low energy, degraded navigation, lost link, operator hold, detection confirmation, and finally mission execution. Anyone can read the tree and know which behavior wins.
- **The geofence sits above everything.** Every course command from every behavior passes through a predictive geofence filter, so no behavior, not even a contingency, can fly into a no-fly zone.
- **Requirement values are named constants tied to requirement IDs.** For example, `LOST_LINK_TRIGGER_S = 30.0  # SYS-MA-002`. Tests are tagged with the same IDs and measure what the aircraft actually did.
- **A realistic link, not a perfect one.** The C2 simulator models latency, dropped messages, outages, range limits, sequence numbers and retries, so contingency logic is tested against messy conditions.
- **Random fault injection, not just scripted tests.** A campaign runs 300 random missions (wind, link outages, GPS jamming, low energy, operator commands) and checks 8 safety properties in every run. It reports a 95 % confidence bound on the failure rate.

## 3. Alternatives rejected

- **A finite-state machine only.** It is common and simple, but with seven competing behaviors the number of transitions grows fast and the priority order becomes hard to audit. The behavior tree makes the order explicit, and a separate mode reporter still gives the operator clear state names.
- **Only scripted scenario tests.** Those tests passed, but they only covered the conditions they were written for. The random campaign found a geofence bug that no scripted test caught (F-5 below).
- **Abort on any link loss.** This is the safest-looking rule, but it meant one aircraft could never finish searching the part of its area that lay beyond radio range (F-2).

## 4. What I tested and found

- **Changing a requirement value in code (Experiment 2).** I changed `LOST_LINK_TRIGGER_S` from `30.0` to `10.0` in `autonomy/executive.py`. The SYS-MA-002 test failed right away (`assert 30.0 < 10.099…`). In the lost-link scenario, the aircraft switched to LOST_LINK at 609 s instead of 629 s. An undocumented "tweak" is caught by verification, and in `sar-uas-mbse` that evidence would turn SYS-MA-002 from VERIFIED to FAILED.
- **Five integration findings.** F-1: the link flapped at the edge of range and produced 274 alerts in one mission, which I fixed by holding at the rally point. F-2: two correct requirements contradicted each other, which led to planned link-loss windows (CP-001). F-3: crosswind pushed the aircraft off its track, which I fixed with wind feed-forward. F-4: the energy margin left only 31 Wh at landing, so a 200 Wh floor was added. F-5: the geofence in strong wind, below.
- **F-5, found by the campaign.** In 2 of 300 random missions, an aircraft holding near a no-fly zone in 10–12 m/s wind drifted into it. The geofence looked ahead at airspeed instead of ground speed, and the rally point was too close to the zone for a holding orbit. I fixed it in both functions (defense in depth): a wind-aware geofence in autonomy and a 300 m holding clearance in the planner. On the same 300 random seeds, the old version fails 2/300 and the fixed version passes 300/300.

## 5. What I'd do next

- Run thousands of campaign missions in parallel to tighten the failure-rate bound (300 clean runs only proves it is below 1.3 %).
- Add multi-aircraft coordination, such as reassigning a lost aircraft's search area to the others, and test against a higher-fidelity flight model.
