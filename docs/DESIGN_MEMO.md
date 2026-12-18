### Design Memo: Mission Autonomy and Command and Control

**Author:** Christiane Lesesne<br>
**Date:** December 2026<br>
**Repository:** uas-mission-autonomy (Mission Autonomy and C2 functions)

#### 1. Problem

Once a drone launches, it has to fly its plan and respond sensibly when conditions change. The radio link can drop, GPS can be jammed, the battery can run lower than expected, wind can pick up, and the operator can send new commands at any time. What matters most is that the aircraft's response is predictable. An operator who can't anticipate what the drone will do next can't supervise it safely.

This repository implements the Mission Autonomy and Command and Control functions from the system design in [sar-uas-mbse](https://github.com/lesesnec/sar-uas-mbse). It verifies 17 of the 24 system requirements through closed-loop simulation.

#### 2. Key decisions

The decision logic is a behavior tree with a fixed priority order, taken directly from requirement SYS-MA-008. Operator abort comes first, followed by low energy, degraded navigation, lost link, operator hold, detection confirmation and, last, normal mission execution. Anyone reading the tree can tell which behavior wins in a conflict. Above all of it sits a predictive geofence. Every course command passes through it, so no behavior, including an emergency one, can steer the aircraft into restricted airspace.

Requirement values appear in the code as named constants labeled with their requirement IDs, such as the 30-second lost-link trigger for SYS-MA-002. The tests carry the same IDs and measure what the simulated aircraft actually did, rather than what the code intended. I also made the simulated radio link deliberately imperfect. It has latency, dropped messages, outages, range limits and retries, so the contingency logic gets tested under realistic conditions instead of ideal ones.

Beyond scripted scenarios, a fault-injection campaign flies 300 randomized missions with random wind, link outages, GPS jamming, low batteries and operator commands. It checks eight safety properties in every run and reports a 95 percent confidence bound on the failure rate.

#### 3. Alternatives considered

A finite-state machine is the more traditional approach and works well for a handful of modes. With seven competing behaviors, though, the number of transitions grows quickly and the priority order becomes hard to audit. The behavior tree keeps that order explicit, and a separate mode reporter still gives the operator clear state names. I also could have relied on scripted tests alone. They all passed, but they only exercised the conditions they were written for, and the randomized campaign later found a bug none of them caught. Finally, I considered treating any loss of link as a reason to abort. That looks like the safest rule, but it meant one aircraft could never finish the part of its area that lay beyond radio range.

#### 4. What I tested and found

As a check on the verification approach, I changed the lost-link trigger in the code from 30 seconds to 10 without changing the requirement. The SYS-MA-002 test failed immediately. In the lost-link scenario, the aircraft entered its contingency mode at 609 seconds instead of 629. An undocumented tweak like that gets caught right away, and in the systems baseline the failed evidence would change the requirement's status from verified to failed.

Simulation turned up five integration findings. At the edge of radio range, the link flapped on and off and generated 274 alerts in a single mission, which I fixed by having the aircraft hold at its rally point after the link returns. Two requirements that were each reasonable turned out to conflict, which led to planned link-loss windows through change proposal CP-001. Crosswind pushed aircraft off their tracks until I added wind feed-forward to the guidance. The original low-energy margin left only 31 Wh at landing, so a fixed 200 Wh floor was added.

The fifth finding came from the randomized campaign. In 2 of 300 missions, an aircraft holding near a no-fly zone in 10 to 12 m/s of wind drifted into it. The geofence had been looking ahead based on airspeed rather than ground speed, and the rally point sat too close to the zone for a holding orbit. I fixed it in both places: the geofence now accounts for wind, and the planner leaves a 300-meter holding clearance. On the same 300 random seeds, the old version fails twice and the fixed version passes every run.

#### 5. Next steps

Three hundred clean runs only show that the failure rate is below about 1.3 percent, so the next step would be running thousands of missions in parallel to tighten that bound. I would also add coordination between aircraft, such as reassigning a lost aircraft's area to the rest of the fleet, and test against a higher-fidelity flight model.
