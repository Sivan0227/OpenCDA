# GFS Screenshot Manifest

This file maps each archived screenshot to its purpose, affected code area, and
the implementation steps that depend on it.

## Architecture

### ARCH_01
- File: `images/architecture/01_two_layer_architecture.png`
- Meaning: overall split between mission-level allocation and motion-level
  trajectory execution.
- Used by steps: `step_01_architecture.md`, `step_03_runtime_integration.md`

### ARCH_02
- File: `images/architecture/02_gfs_fsm_relation.png`
- Meaning: GFS decides `d_adt^e`; FSM consumes `d_adt^e` together with online
  required deceleration and lane-change feasibility to choose `q_i(t)`.
- Used by steps: `step_01_architecture.md`,
  `step_03_runtime_integration.md`

### ARCH_03
- File: `images/architecture/03_trigger_and_lifecycle.png`
- Meaning: GFS is one-shot at `t_e`; FSM execution remains continuous through
  `[t_e, t_f]`; actual trigger is TTC below threshold.
- Used by steps: `step_02_event_trigger.md`,
  `step_03_runtime_integration.md`, `step_05_training_loop.md`

## Features

### FEAT_01
- File: `images/features/04_feature_overview.png`
- Meaning: GFS input vector is `z(t_e) = [R_lon, H_risk, C_space, G_cap]`.
- Used by steps: `step_02_event_trigger.md`,
  `step_04_feature_pipeline.md`, `step_05_training_loop.md`

### FEAT_02
- File: `images/features/05_required_longitudinal_decel.png`
- Meaning: defines per-vehicle required deceleration under the current event.
- Notes: first version only needs static obstacle scenes; `tau` should reuse
  `inter_gap`; `L_f` is obstacle length; `s_safe` uses
  `emergency_safey_gap`; `x_f` should match the existing obstacle reference
  point used by runtime planning.
- Used by steps: `step_04_feature_pipeline.md`,
  `step_06_logging_and_data.md`

### FEAT_03
- File: `images/features/06_risk_metrics.png`
- Meaning: compute `R_lon` and `H_risk` from normalized required deceleration.
- Notes: unify the maximum deceleration to `9`; `H_risk` should use all platoon
  members at trigger time.
- Used by steps: `step_04_feature_pipeline.md`,
  `step_06_logging_and_data.md`

### FEAT_04
- File: `images/features/07_compression_space.png`
- Meaning: defines internal compressible space `C_space`.
- Used by steps: `step_04_feature_pipeline.md`,
  `step_06_logging_and_data.md`

### FEAT_05
- File: `images/features/08_gap_capacity.png`
- Meaning: defines lateral gap accommodation capacity `G_cap`.
- Notes: build a reusable helper that returns lane-change feasibility `0/1` for
  a given candidate direction. Runtime IDM logic can call it once for the
  chosen direction; GFS should call it twice to evaluate both neighboring
  directions.
- Used by steps: `step_04_feature_pipeline.md`,
  `step_03_runtime_integration.md`

## Output

### OUT_01
- File: `images/output/09_output_mapping.png`
- Meaning: map normalized output `y*` to event threshold `d_adt^e`.
- Constraint: current project requirement is `d_min = 1`, `d_max = 9`, and the
  old `4.8` screenshot value should be treated as outdated.
- Used by steps: `step_03_runtime_integration.md`,
  `step_05_training_loop.md`

## Fuzzy Rules

### FUZ_01
- File: `images/fuzzy_rules/10_fuzzy_system_design.png`
- Meaning: fuzzy membership functions, rule activation, Sugeno output, and
  final mapping to `d_adt^e`.
- Used by steps: `step_05_training_loop.md`,
  `step_07_package_layout.md`

### FUZ_02
- File: `images/fuzzy_rules/11_initial_rules.png`
- Meaning: recommended initial rule logic before optimization.
- Used by steps: `step_05_training_loop.md`

## Costs

### COST_01
- File: `images/costs/12_longitudinal_cost.png`
- Meaning: longitudinal cumulative deceleration cost.
- Used by steps: `step_05_training_loop.md`,
  `step_06_logging_and_data.md`

### COST_02
- File: `images/costs/13_waiting_cost.png`
- Meaning: waiting-to-lane-change cost for vehicles blocked from dissolving.
- Used by steps: `step_05_training_loop.md`,
  `step_06_logging_and_data.md`

### COST_03
- File: `images/costs/14_lateral_comfort_cost.png`
- Meaning: lateral comfort cost during lane changes.
- Used by steps: `step_05_training_loop.md`,
  `step_06_logging_and_data.md`

## Training

### TRAIN_01
- File: `images/training/15_training_scenarios.png`
- Meaning: first-version training scenes use static obstacles and fixed ego
  speed/time gap, varying surrounding traffic flow and TTC threshold.
- Notes: updated ODD variables are TTC lead time
  `{2.0, 2.5, 3.0, 3.5, 4.0}` s, surrounding flow
  `{0, 600, 1200, 1800, 2400}` veh/h/lane, platoon speed
  `{80, 90, 100}` km/h, and lane-change time `2.5 s`. Large fixed-policy
  experiments use Latin hypercube samples with shared random seeds and a
  held-out test ODD split.
- Used by steps: `step_05_training_loop.md`

### TRAIN_02
- File: `images/training/16_training_evaluation_loop.png`
- Meaning: evaluate each parameter vector across scenarios, collect event data,
  and compute fitness.
- Used by steps: `step_05_training_loop.md`,
  `step_06_logging_and_data.md`

### TRAIN_03
- File: `images/training/17_genetic_algorithm_flow.png`
- Meaning: GA loop: selection, crossover, mutation, elitism, validation, and
  best-individual persistence.
- Used by steps: `step_05_training_loop.md`
