# GFS Decision Log

This file records the current implementation decisions that are already stable
enough to code against.

## Runtime Integration

- Reuse the existing FSM head-vehicle emergency trigger path as the GFS trigger.
- GFS is one-shot per event.
- Almost every place currently using `accept_dece` for feasibility checks should
  be switched to the GFS-derived event threshold.
- The event-level threshold should also be written into the trajectory CSV on
  every row for easier aggregation.

## Feature Definitions

- `tau = inter_gap`
- `s_min = emergency_safey_gap`
- `s_safe = emergency_safey_gap`
- `L_f = obstacle length`
- `x_f = same obstacle reference point used by current runtime planning`
- `H_risk = std` over all platoon vehicles at trigger time
- `a_max = 9`

## G_cap Design

`G_cap` should not be a fixed constant.

Recommended implementation:

1. Extract the current lane-change waiting / safe-to-change logic into a
   reusable helper function.
2. The helper should answer feasibility for one requested direction and one
   vehicle as a `0/1` value.
3. Runtime IDM/FSM code can call it once for the already chosen direction.
4. GFS feature extraction should call it twice per vehicle, once for left and
   once for right, then combine them into a single per-vehicle `c_i(t_e)`.
5. Aggregate all per-vehicle `c_i(t_e)` values with the weighted formula from
   the screenshots to obtain `G_cap`.

This keeps runtime logic and GFS feature logic aligned and avoids maintaining
two different safety checks.

## Event Duration And Cost Window

- Event duration should be time-defined rather than only state-defined.
- Initial default target is `30 s`.
- This duration should be tied to the same scenario-family parameter set used
  by `platoon_split_3lane_long_cosim`.
- Once a CAV enters `SINGLE` mode and has completed the lane change for `1 s`,
  its subsequent cost is excluded from training.

## Training Setup

- Static obstacle scenes only for the first version.
- Time gap fixed at `0.6`.
- TTC trigger lead times should include:
  `2.0`, `2.5`, `3.0`, `3.5`, and `4.0` s.
- Surrounding-flow settings should include five levels:
  `0`, `600`, `1200`, `1800`, and `2400` veh/h/lane.
- Platoon speed settings should include `80`, `90`, and `100` km/h.
- Emergency lane-change time is fixed at `2.5 s`.
- Traffic flow should be modified by editing the existing SUMO/XML flow fields.
- Large experiments should not run the full factorial grid directly. They use
  Latin hypercube ODD samples, with 300 to 500 sampled ODD scenes and 20 SUMO
  random seeds per scene.
- Because the current ODD variables are discrete, sample counts above the
  75 unique `(flow, TTC, speed)` triples may repeat ODD bins with different
  sample ids and random seeds.
- All strategies must reuse the same `(ODD scene, random seed)` cases.
- Post-training experiments compare fixed policies and use held-out `test` ODD
  combinations unseen by the training split.

## GA Defaults

The reference paper has useful qualitative guidance on the loop
(population -> fitness -> crossover -> mutation -> validation -> best model),
but it does not give a single universal parameter set that should be copied as
is for this project.

Proposed first runnable defaults:

- Membership functions per input: `3` (`Low`, `Medium`, `High`)
- Consequent representation: continuous Sugeno singleton output
- Population size: `40`
- Max generations: `30`
- Elite count: `2`
- Crossover rate: `0.8`
- Mutation rate: `0.1`
- Validation frequency: every generation
- Early stop: validation cost does not improve for `8` generations

These are intended as a practical starting point and can be revised once the
first end-to-end training loop runs.
