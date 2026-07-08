# Step 04: Build The GFS Feature Pipeline

## Goal

Compute the four event-level GFS input features from the current platoon state
at trigger time.

## Read These Screenshots

- `FEAT_01`
- `FEAT_02`
- `FEAT_03`
- `FEAT_04`
- `FEAT_05`

## Features

- `R_lon`: maximum normalized required deceleration.
- `H_risk`: standard deviation of member risk.
- `C_space`: compressible internal platoon space.
- `G_cap`: lateral gap accommodation capacity.

## Important Constraints

- First version only needs static obstacle scenes.
- Do not feed raw per-vehicle states directly into GFS.
- Reuse existing lane-change collision checking instead of inventing a second
  incompatible online judge.

## Deliverables

- Feature extractor placeholders.
- Explicit event snapshot schema for the four features and raw supporting data.
