# Step 06: Record GFS Intermediate Data

## Goal

Persist enough online and offline data to replay GFS decisions, debug the
runtime path, and compute training costs.

## Read These Screenshots

- `FEAT_02`
- `FEAT_03`
- `FEAT_04`
- `COST_01`
- `COST_02`
- `COST_03`
- `TRAIN_02`

## Data To Record

- Event metadata: event id, trigger tick, TTC at trigger, obstacle type.
- Raw per-vehicle quantities used to build features.
- Final feature vector `z(t_e)`.
- GFS normalized output `y*`.
- Mapped threshold `d_adt^e`.
- FSM decision sequence through the event.
- Longitudinal, waiting, and lateral-comfort cost traces.

## Storage Strategy

- Keep runtime event logs independent from model parameters.
- Use a structured per-event record format that training can ingest directly.
- Store enough metadata to recompute features or verify them offline.

## Deliverables

- Event logger placeholder.
- Data schema placeholder.
- Suggested output directories for runtime and training artifacts.
