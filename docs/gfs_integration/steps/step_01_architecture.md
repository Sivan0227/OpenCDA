# Step 01: Lock The Integration Architecture

## Goal

Keep GFS as a mission-level threshold allocator and leave trajectory execution
 to the existing motion layer.

## Read These Screenshots

- `ARCH_01`
- `ARCH_02`

## Decisions Fixed In This Step

- GFS does not directly generate trajectories.
- FSM remains the continuous online maneuver allocator.
- Motion planners still execute braking, platoon compression, or constrained
  lane-change trajectories.
- GFS output is an event-scoped threshold rather than a direct control command.

## Code Areas To Align

- `opencda/core/application/platooning/fsm.py`
- `opencda/core/application/platooning/platoon_behavior_agent.py`
- `opencda/core/application/platooning/gfs/`

## Deliverables

- Dedicated `gfs` package structure.
- Runtime plan that shows where GFS is called and where FSM consumes the
  resulting threshold.
