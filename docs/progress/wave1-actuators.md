# Wave 1 · C · Actuators + sizing

**Branch:** `wave1/actuators` (push with `GIT_TERMINAL_PROMPT=0 git push origin HEAD:wave1/actuators`)
**Owns:** `actuators/` (not the schema), `engine/sizing/`, this file.

**Goal:** a catalog of real actuators checked against official datasheets, a list of official STEP files (not downloaded), and a sizing engine that computes the torque each joint needs and checks it against the chosen actuator.

## Done
- [x] Read contracts (`docs/architecture.md`, both schemas, catalog, `spec/examples/arm.robot.json`)
- [x] Catalog verified against myactuator.com spec sheets (X4-36-L, X8-120, RH-25), ROBOTIS docs and feetechrc.com; added X6-60, X10-200, STS3250. X12-320 and RH-32 are not on myactuator.com: left unverified.
- [x] Generic servo ids now point at real models (STS3215 12 V, STS3215 7.4 V, XL330-M288-T); ids unchanged
- [x] `actuators/README.md`: how numbers were read, changes table, official STEP/zip URLs (nothing downloaded)
- [x] `engine/sizing/` (pure Python): static gravity + payload, limit sweep, pose files, trajectory inertia term, stance re-rooting for legs, pose-free bound, `--mjcf` MuJoCo inverse dynamics; writes a sized copy, never the spec
- [x] 12 pytest cases (hand-computed), all passing, MuJoCo included
- [x] Arm example sized: `engine/sizing/out/arm.*` (results below)
- [x] Leg-stance fix: the stance foot stays flat and only poses with the CoM over the sole count (footprint from `engine/sizing/examples/biped.overrides.json`). 16 tests pass.
- [x] Sized `bimanual` (wave1/bimanual-cad @3fc3f64) and `biped` (wave1/biped-cad @fadf0b4): `engine/sizing/out/` (results below)

## Arm results (rated basis, margin 1.5, 2745 poses)

| joint | spec demo | required | zero pose | actuator capacity | margin | status |
|---|---|---|---|---|---|---|
| base_yaw | 0.5 | 0 (vertical axis) | 0 | 0.64 rated | inf | pass (needs a trajectory to size) |
| shoulder_pitch | 2.13 | 1.216 | 0.740 | 0.98 rated (2.94 stall) | 0.81 (2.42 on stall) | fail on rated |
| elbow_pitch | 1.1 | 0.573 | 0.463 | 0.64 rated (1.91 stall) | 1.12 (3.33 on stall) | fail on rated |
| wrist_pitch | 0.35 | 0.137 | 0.035 | 0.52 stall | 3.79 | pass |
| finger slides | 0.3 | not sized | | | | |

## Two-arm results (wave1/bimanual-cad @3fc3f64; same on both sides; 0.2 kg payload per hand)

| joint | required | actuator | margin rated / stall | status |
|---|---|---|---|---|
| shoulder_yaw | 0 (vertical axis) | servo-30kgcm | | needs a trajectory |
| shoulder_pitch | 1.111 | servo-30kgcm (0.98 / 2.94) | 0.88 / 2.65 | fail on rated |
| elbow_pitch | 0.564 | servo-20kgcm (0.64 / 1.91) | 1.14 / 3.39 | fail on rated |
| wrist_pitch | 0.199 | servo-6kgcm (0.52 stall) | 2.61 | pass |
| wrist_roll | ~0 | servo-6kgcm | | pass |

## Biped results (wave1/biped-cad @fadf0b4; 23.3 kg; single support on each foot, balanced, 100k poses per stance)

Command: `uv run engine/sizing/size.py <biped.robot.json> --overrides engine/sizing/examples/biped.overrides.json --max-poses 100000`

| joint (left; right within 4%) | required | actuator (rated) | margin rated / peak | status |
|---|---|---|---|---|
| hip_yaw | 39.7 | X8-120 (43) | 1.08 / 2.65 | fail on rated |
| hip_roll | 43.4 (right 44.7) | X8-120 (43) | 0.99 / 2.42 | fail on rated |
| hip_pitch | 40.2 | X12-320 (85, unverified) | 2.12 / 7.97 | pass |
| knee | 46.1 | X12-320 (85, unverified) | 1.85 / 6.95 | pass |
| ankle_pitch | 32.0 = 228.7 N x 140 mm to the toe edge | X8-120 (43) | 1.34 / 3.28 | fail on rated |
| ankle_roll | 12.6 = 228.7 N x 55 mm (half the sole width) | X4-36-L (10.5) | 0.84 / 2.70 | fail on rated |

These are static envelopes over any balanced single-support pose within the joint limits. The hip and knee worst cases are extreme poses (hip roll 45° with hip pitch -110°). Walking loads need a trajectory (from workstream E) or MuJoCo. The X12-320 used for hip pitch and knee is not on myactuator.com. Among verified actuators, only the RH-25 (108 N·m rated, 2.42 kg) passes the knee at 1.5.

The demo values are 1.7-2.6x higher than the static worst case. They pass easily against stall torque, but shoulder and elbow fail against Feetech's rated (continuous) torque.

## Next
- [ ] Wave 2: run the `--mjcf` path on real MJCFs; add RH-17 / RH-20 if the humanoid needs harmonic joints

## Decisions
- MyActuator sheets have no peak-torque row: peak = min(torque in model name, Kt x peak/stall current); explained per entry in `notes`.
- Generic servo ids kept (arm example uses them) but now describe specific real servos.
- Box servos get a bounding-cylinder `size_mm`; real box dims in `notes`.
- Sizing checks against rated torque by default (gravity holding is continuous); `--basis peak` for stall.
- Joint origins read as robot-frame positions at the zero pose (as the arm example does); `--origins relative` supported.
- Prismatic joints are reported, not sized (no grip force or transmission in the spec).

## Open questions (schema changes for integration)
1. `joint.origin_mm` frame is ambiguous ("origin in millimetres"): the arm uses robot-frame zero-pose positions. Pin it in the schema/architecture so A and B agree.
2. Parts have no mass or centre of mass for non-printed parts (electronics, batteries, bought metal). Suggest optional `part.mass_kg` and `part.com_mm`. The engine accepts them through `--overrides` meanwhile.
3. `required_torque_nm` cannot express prismatic loads. Suggest `required_force_n`, plus gripper `grip_force_n` in requirements.
4. `payload_kg` per robot is ambiguous for bimanual (per hand or total?). The engine puts the full payload on each hand.
5. Actuator schema: `size_mm` only fits cylinders (box servos need `box_mm`). There is no `peak_torque_basis` / `stall_torque_nm` distinction, and no field for rated voltage per torque figure.
6. RMD-X12-320 and RH-32 are not on myactuator.com: drop them or keep them as unverified?

## How to verify
- `uv run spec/validate.py` passes
- `uv run --with pytest --with mujoco pytest engine/sizing/tests` (12 pass)
- `uv run engine/sizing/size.py spec/examples/arm.robot.json` reproduces the table above
