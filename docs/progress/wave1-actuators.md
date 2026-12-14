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

## Arm results (rated basis, margin 1.5, 2745 poses)

| joint | spec demo | required | zero pose | actuator capacity | margin | status |
|---|---|---|---|---|---|---|
| base_yaw | 0.5 | 0 (vertical axis) | 0 | 0.64 rated | inf | pass (needs a trajectory to size) |
| shoulder_pitch | 2.13 | 1.216 | 0.740 | 0.98 rated (2.94 stall) | 0.81 (2.42 on stall) | fail on rated |
| elbow_pitch | 1.1 | 0.573 | 0.463 | 0.64 rated (1.91 stall) | 1.12 (3.33 on stall) | fail on rated |
| wrist_pitch | 0.35 | 0.137 | 0.035 | 0.52 stall | 3.79 | pass |
| finger slides | 0.3 | not sized | | | | |

The demo values are 1.7-2.6x higher than the static worst case. They pass easily against stall torque, but shoulder and elbow fail against Feetech's rated (continuous) torque.

## Next
- [ ] Run sizing on `bimanual` / `biped` specs once workstreams A and B push them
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
