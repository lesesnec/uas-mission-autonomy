# Integration findings

These are problems the closed-loop simulation found that the requirements and
the design review did not catch. Each one is reproducible from a scenario file
in `scenarios/`.

| ID | Finding | Severity | Status |
|---|---|---|---|
| F-1 | Holding where the link came back causes link flapping and an alert storm | High | **Fixed** (design change) |
| F-2 | Planner allows out-of-range search legs, but autonomy treats leaving range as a contingency | High | **Open**. Change proposal CP-001 |
| F-3 | A steady crosswind leaves a cross-track offset that breaks SYS-MA-001 above ~9 m/s | High | **Fixed** (wind feed-forward) |
| F-4 | The 10 % low-energy margin is too small in absolute terms when power draw is high | Medium | **Open**. Change proposal CP-002 |

---

## F-1 Link flapping after recovery

**Seen in:** `full_mission_3_aircraft.yaml`, TERN-3.

The first implementation of SYS-MA-003 held position *where the link was
regained*. By definition, that point is on the edge of radio range. The 200 m
holding orbit carried the aircraft in and out of range every ~50 s. The ground
station raised **274 alerts** in one mission, which no single operator
supervising three aircraft (STK-005) could handle.

**Fix:** after link recovery, the aircraft holds at the plan's rally point,
which the planner placed at 80 % of link range. After the fix, the same scenario
produces **7 alerts**.

**Lesson:** SYS-MA-003 says *what* to do ("hold and await the operator") but
not *where*. The requirement needs that detail.

## F-2 Planned out-of-range legs vs. lost-link contingency

**Seen in:** `full_mission_3_aircraft.yaml`, TERN-3.

![full mission](img/full_mission_3_aircraft.png)

The planner flags legs beyond link range but still plans them (SYS-MP-005
permits this). In flight, Mission Autonomy treats any 30 s without the link as a
contingency (SYS-MA-002). It leaves the search and flies to the rally point.
TERN-3's sub-area extends beyond 50 km, so **TERN-3 can never finish its
search**. Each RESUME from the operator sends it back out of range, and the
cycle repeats.

The two requirements were each written correctly but contradict each other.
Neither function's unit tests could find this. Only running the whole system
did.

**Change proposal CP-001** (for the next design review). Options:

| Option | Pros | Cons |
|---|---|---|
| A. Planner must keep every SEARCH leg inside link range | Simple; no autonomy change | Loses coverage of the far part of the area (~4 % of coastal_a) |
| B. ICD-002 gains `plannedLinkLossWindows`; autonomy suppresses LOST_LINK on pre-approved legs and reports on return | Keeps coverage; operator approved the gap at plan time | New interface field; needs a time limit on planned silence |
| C. Relay: one aircraft loiters as a comms relay | Full coverage, link maintained | Costs one aircraft of search capacity |

Recommendation: **B**, with a maximum planned silence of 10 min. This changes
SYS-MP-005, SYS-MA-002 and ICD-002.

## F-3 Crosswind cross-track error

**Seen in:** `mt1_nominal_detection.yaml` (15 m/s crosswind).

The first guidance law steered *course* with a lookahead of L = 120 m. In a
steady crosswind w, it settles where the correction angle equals the crab angle.
That leaves a steady offset of L·tan(asin(w/V)):

| Crosswind | Predicted | Measured, no feed-forward | Measured, with feed-forward |
|---|---|---|---|
| 0 m/s | 0 m | 1.3 m | 1.3 m |
| 7 m/s | 35 m | 37.8 m | 11.4 m |
| 10 m/s | 52 m | 57.3 m ❌ | 16.2 m |
| 15 m/s | 90 m | 105.4 m ❌ | 24.4 m |

(Max steady-state cross-track error on search lanes, excluding the 500 m
turn-settling zone at each end of a leg.)

**Fix:** a wind-triangle feed-forward. Wind is estimated as GNSS ground velocity
minus air velocity (60 s average). The commanded heading is then crabbed into
the wind. `test_ma_001_crosswind_without_feedforward_fails` keeps the
pre-fix behaviour as a regression check.

## F-4 Low-energy margin

**Seen in:** `mt4_low_energy.yaml`.

SYS-MA-005 triggers the return at *RTL energy + 10 %*. With 50 % higher power
draw than planned, the aircraft landed with **31 Wh (0.8 % of capacity)**. That
meets the requirement, but a single go-around on landing would use up the margin.

**Change proposal CP-002:** change the trigger to
`RTL energy × 1.10 + 200 Wh` (a fixed floor of 5 % of capacity).
