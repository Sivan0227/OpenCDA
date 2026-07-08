# GFS Integration Workspace

This directory stores the design artifacts and implementation plan for adding
the `GFS` mechanism to the existing OpenCDA platooning stack.

## Latest Algorithm Reference

The current thesis-facing algorithm descriptions are consolidated in
`latest_algorithm_reference/`.  Those files supersede older notes in this
directory when there is a conflict, including the latest cost definition with
no default fixed lane-change cost and the optional rolling GFS / dynamic FSM
switching mechanism.

## Goal

Integrate GFS as a mission-level maneuver allocation layer above the current
FSM-based emergency handling logic.

Current design constraints from the screenshots and notes:

- GFS and FSM stay in the mission layer, while the motion layer still executes
  the chosen trajectory.
- GFS is triggered once at event time `t_e`, primarily when TTC falls below a
  threshold.
- GFS outputs an event-level acceptable deceleration threshold
  `d_adt^e in [1, 9]`.
- The AH-IDM acceptable deceleration in FSM is determined by the current GFS
  output.
- GFS intermediate data must be recorded for debugging, replay, and training.
- GFS implementation should live in an isolated folder with subfolders.
- Training should have its own automated loop runner script.

## Directory Layout

- `images/architecture/`: screenshots describing mission/motion split and GFS
  versus FSM relationship.
- `images/features/`: screenshots defining the GFS input features.
- `images/output/`: screenshots defining how the normalized output maps to the
  event-level deceleration threshold.
- `images/fuzzy_rules/`: screenshots for fuzzy system structure and initial
  rules.
- `images/costs/`: screenshots defining training objective terms.
- `images/training/`: screenshots for training scenario design and GA flow.
- `steps/`: implementation guide split into actionable phases.
- `training_plan.md`: automated GFS parameter optimization plan and runbook.
- `post_training_validation.md`: fixed-policy validation runbook for the
  action-mechanism and GFS-ablation experiments.
- `gfs_rule_expansion_diagnostics.md`: runbook for migrating the current
  4-parameter / 5-rule GFS to a 15-parameter weighted 10-rule policy, then
  running a small training and diagnostic pass.
- `hitl_validation_design.md`: human-in-the-loop scenario allocation runbook
  using a constrained stratified randomized incomplete block design.
- `manifest.md`: image index and traceability map.

## Expected Code Touchpoints

- `opencda/core/application/platooning/fsm.py`
- `opencda/core/application/platooning/platoon_behavior_agent.py`
- `opencda/core/application/platooning/gfs/`
- `scripts/gfs/`

## Immediate Implementation Strategy

1. Add a dedicated `gfs` package under the platooning application layer.
2. Keep feature extraction, policy inference, logging, and training utilities
   separated.
3. Route the current FSM emergency path through a GFS-triggered threshold
   update instead of keeping the AH-IDM acceptable deceleration fixed.
4. Record event-level inputs, outputs, and trajectory-derived costs so the same
   data can support debugging and training.
5. Run training from standalone scripts to avoid coupling the optimization loop
   to the online simulation logic.

## Confirmed Design Decisions

- GFS trigger reuses the current FSM head-vehicle emergency trigger path. It
  does not introduce a second TTC trigger implementation.
- `tau` in the required-deceleration formula is treated as the current
  `inter_gap` parameter.
- `s_min` and `s_safe` both use `emergency_safey_gap`.
- `L_f` uses the obstacle length.
- `x_f` should use the same obstacle reference point currently used by the
  trajectory-planning / emergency-planning path.
- The maximum deceleration should be unified to `9`, not `4.8`.
- Event duration is time-defined. The current initial target is `30 s`, and the
  same parameter family should be aligned with the one already used in
  `platoon_split_3lane_long_cosim`.
- Once a CAV enters `SINGLE` mode and has completed lane change for `1 s`, its
  subsequent cost should be excluded from GFS training objectives.
- GFS training uses a two-layer collision-avoidance objective. Unsafe episodes
  receive `M_fail`; safe episodes compare maneuver cost only:
  braking intervention `J_B` plus lateral dissolution maneuver `J_L`. The
  legacy CSV columns map `J_lon -> J_B`, `J_lat_comfort -> J_L`, and
  `J_wait -> 0`.
- `H_risk` uses all platoon vehicles because GFS is a one-shot decision taken
  at the trigger time when the platoon is still complete.
- GFS intermediate data should be stored through the existing trajectory CSV
  path by adding the event-level acceptable deceleration and related fields per
  row.
- The first training scene family should use static obstacles only, fixed time
  gap `0.6`, TTC lead times `{2.0, 2.5, 3.0, 3.5, 4.0}`,
  surrounding-flow levels `{0, 600, 1200, 1800, 2400}` veh/h/lane, platoon
  speeds `{80, 90, 100}` km/h, and emergency lane-change time `2.5 s`.
- Large fixed-policy experiments should use Latin hypercube ODD samples
  instead of the full factorial grid. The default strategy comparison design
  uses 400 sampled ODD scenes and 20 shared random seeds per scene. Since the
  current ODD variables are discrete, sampled scenes can repeat the same
  `(flow, TTC, speed)` bin with different sample ids and seeds.
- Post-training comparison evaluates fixed policies on the held-out `test`
  ODD split so that exact `(flow, TTC, speed)` triples are unseen during the
  training split.
- During sampled mixed training stages, each GA generation draws one shared
  common-case set; every individual in that generation is evaluated on the
  same cases, and the next generation may draw a new set.
- The thesis validation experiments after training are kept layered: one
  experiment compares contraction-only, dissolution-priority, and complete
  GFS-FSM actions over all 75 ODD combinations; the other compares complete
  GFS-FSM with fixed FSM deceleration thresholds over the same shared cases.
- GFS-ablation validation fixes the FSM and trajectory planner, traverses a
  `b_tol` grid for every test case, filters fixed-threshold runs by `F_safe=1`,
  and uses the minimum feasible `J_man` as the per-case oracle before comparing
  the trained GFS output cost against that oracle.
- Human-in-the-loop validation uses a constrained stratified randomized
  incomplete block design: each of 10 participants completes 10 formal scenes
  plus 2 practice scenes, while the 100 formal rounds cover every one of the 75
  ODD combinations at least once.

## Naming Conventions

- `R_lon`: maximum longitudinal risk.
- `H_risk`: risk heterogeneity across platoon members.
- `C_lon`: marginal longitudinal contraction benefit, kept compatible with
  the legacy `C_space` debug field.
- `G_cap`: lateral gap accommodation capacity.
- `d_adt^e`: event-level acceptable deceleration threshold.
- `y*`: normalized GFS output.

## Open Items

- Training and comparison scenario generation should vary TTC, surrounding
  flow, platoon speed, lane-change time, and shared SUMO random seed.
- Current screenshots constrain the first version to static obstacle scenarios.
