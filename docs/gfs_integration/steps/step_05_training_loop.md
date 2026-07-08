# Step 05: Build The Offline Training Loop

## Goal

Train the GFS fuzzy system parameters offline with an automated recurring
evaluation loop.

## Read These Screenshots

- `OUT_01`
- `FUZ_01`
- `FUZ_02`
- `COST_01`
- `COST_02`
- `COST_03`
- `TRAIN_01`
- `TRAIN_02`
- `TRAIN_03`

## First-Version Training Scope

- Static obstacle scenes only.
- Keep time gap fixed at 0.6.
- Vary TTC lead time over `{2.0, 2.5, 3.0, 3.5, 4.0}` s.
- Vary surrounding traffic flow over `{0, 600, 1200, 1800, 2400}`
  veh/h/lane.
- Vary platoon speed over `{80, 90, 100}` km/h.
- Keep emergency lane-change time at `2.5 s`.
- Use Latin hypercube ODD samples for large fixed-policy experiments and
  expand each sampled scene with shared random seeds.

## Training Outputs

- Best fuzzy membership parameters.
- Best rule consequents.
- Validation metrics across held-out scenarios.
- Persisted artifacts that can be loaded by the runtime inference module.

## Automation Expectations

- One command should run the train-evaluate-select loop.
- Validation scenarios should run every generation.
- Best individual should be persisted regularly.
- The concrete curriculum, parameter encoding, buffers, logs, and plots are
  documented in `../training_plan.md`.

## Deliverables

- Training script scaffold under `scripts/gfs/`.
- Training package placeholders under `opencda/.../gfs/training/`.
