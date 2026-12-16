# Follow-up validation plan (PROPOSALS ONLY - nothing has been started)

Follows TIER2_ENGINEERING_REVIEW.md. Order fixed by the owner at the formation-programme closure (2026-12-04). Every
item needs the owner's approval before it starts; items 1-5 add evidence only, item 6 is the decision point for any
behaviour change. No item weakens a safety margin or an acceptance criterion; planner inflation, footprint dimensions,
clearance thresholds, the runtime separation guard, controllers / tracking, Nav2, follower controllers, safety
supervisors, fleet monitor and leader-state publisher stay unchanged unless item 6 is approved.

| # | Item | Type | Content | Acceptance / safety checks | Effort |
|---|---|---|---|---|---|
| 1 | Diagnostic logging | mission metrics + harness only (no behaviour change) | log the robots' start poses with every FormationPlan; record time, pair and value of the minimum ground-truth complete-outline gap (time-resolved); per-robot cross-track and schedule lag over time | unit tests; one Gazebo smoke session; outputs identical in behaviour to the current code | small |
| 2 | Re-run the older dedicated Gazebo regression suite | Gazebo | reverse, estop_nav, estop_fault, silent_heartbeat, silent_wifi, f_one, f_comm, leader_lidar, nav_baseline, demo_nav (warehouse) | each scenario's existing pass criteria, unchanged; no collisions; failures investigated before item 3 | ~3-4 h |
| 3 | Normal Gazebo execution of diamond, v and two_teams | Gazebo | column -> F (hold 10 s) -> column from the rendezvous, factory, seed 1 (seeds 2-3 if approved) with item 1 logging | approved Tier 2 criteria: slot <= 0.15 m; heading <= 0.25 rad (drivable) / static policy; ground-truth outline gap >= 0.10 m; hold still; no separation freeze; two_teams return via the existing column verification -> READY | ~1 h |
| 4 | Offline investigation of A-02, A-03, C-04 | offline (PLANNED) | replay the refused cases from item 1's start poses; feasibility vs measured column spacing (0.70-0.95 m) and 2 cm positioning noise for column -> each formation; quantify the preview / execute flip rate (C-04) | results labelled PLANNED; complete-footprint verification unchanged | medium |
| 5 | Instrumented investigation of A-04 clearance and tracking | Gazebo | column -> cross and column -> diamond, 3 deployment seeds each, with item 1 logging; executed vs planned clearance; where and when the minimum occurs | hard limit 0.10 m; runtime guard 0.38 m unchanged; report every value | ~1.5 h |
| 6 | Spacing-control and planner changes | **owner decision** | present, with the evidence of items 1-5: spacing re-verification / creep before a transition; start-obstacle model or staged transition in the planner; executing a previewed plan; tracking / runtime-check options | any approved change: Tier 1 re-run + Gazebo repeats of items 3-5 before acceptance | - |

Every Gazebo item runs one isolated session at a time, never alongside a benchmark; results are simulation evidence
only, not physical safety validation.
