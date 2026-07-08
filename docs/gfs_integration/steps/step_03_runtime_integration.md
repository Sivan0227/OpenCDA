# Step 03: Route GFS Output Into FSM And AH-IDM

## Goal

Make the FSM and AH-IDM consume the event-level GFS threshold instead of a
fixed acceptable deceleration value.

## Read These Screenshots

- `ARCH_02`
- `ARCH_03`
- `OUT_01`

## Decisions Fixed In This Step

- Current project requirement sets `d_min = 1` and `d_max = 9`.
- The AH-IDM acceptable deceleration in FSM is determined by GFS output.
- GFS output is event-scoped and should be accessible from the platoon behavior
  agent emergency path.

## Likely Touchpoints

- `platoon_behavior_agent.py`
  Current constructor initializes `accept_dece` and uses it in IDM emergency
  branches.
- `fsm.py`
  FSM enum remains the same for now; integration likely happens through state
  transition logic rather than new enum values in the first scaffold pass.

## Deliverables

- Runtime config placeholder for output range.
- Interface placeholder for `compute_event_threshold(...)`.
- Notes on where `accept_dece` will be updated during an event.
