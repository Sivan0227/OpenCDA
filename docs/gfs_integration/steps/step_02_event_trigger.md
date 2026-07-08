# Step 02: Define The GFS Trigger Lifecycle

## Goal

Trigger GFS exactly once per emergency event and keep that output fixed through
the event window.

## Read These Screenshots

- `ARCH_03`
- `FEAT_01`

## Decisions Fixed In This Step

- Event start `t_e` is aligned with the existing emergency risk trigger.
- Actual first-version trigger condition is TTC below threshold.
- GFS runs one-shot at `t_e`.
- `d_adt(t) = d_adt^e` for the remainder of the event until recovery.

## Runtime Expectations

- Add event state that knows whether GFS has already fired for the current
  emergency.
- Reset that state when the event ends.
- Preserve the per-event threshold for all downstream AH-IDM/FSM logic.

## Deliverables

- Trigger manager placeholder.
- Event-context record placeholder.
