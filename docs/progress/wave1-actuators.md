# Wave 1 · C · Actuators + sizing

**Branch:** `wave1/actuators` (push with `GIT_TERMINAL_PROMPT=0 git push origin HEAD:wave1/actuators`)
**Owns:** `actuators/` (not the schema), `engine/sizing/`, this file.

**Goal:** a catalog of real actuators checked against official datasheets, a list of official STEP files (not downloaded), and a sizing engine that computes the torque each joint needs and checks it against the chosen actuator.

## Done
- [x] Read contracts (`docs/architecture.md`, both schemas, catalog, `spec/examples/arm.robot.json`)
- [x] Catalog verified against myactuator.com spec sheets (X4-36-L, X8-120, RH-25), ROBOTIS docs and feetechrc.com; added X6-60, X10-200, STS3250. X12-320 and RH-32 are not on myactuator.com: left unverified.
- [x] Generic servo ids now point at real models (STS3215 12 V, STS3215 7.4 V, XL330-M288-T); ids unchanged
- [x] `actuators/README.md`: how numbers were read, changes table, official STEP/zip URLs (nothing downloaded)

## Next
- [ ] `engine/sizing/`: static gravity + payload model, pose sweep, trajectory input, MuJoCo flag
- [ ] pytest with hand-computed cases
- [ ] Run on `spec/examples/arm.robot.json`; compare with the demo values

## Decisions
- MyActuator sheets have no peak-torque row: peak = min(torque in model name, Kt x peak/stall current); explained per entry in `notes`.
- Generic servo ids kept (arm example uses them) but now describe specific real servos.
- Box servos get a bounding-cylinder `size_mm`; real box dims in `notes`.

## Open questions
(filled in as found)

## How to verify
- `uv run spec/validate.py` passes
