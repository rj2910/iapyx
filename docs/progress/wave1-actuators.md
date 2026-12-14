# Wave 1 · C · Actuators + sizing

**Branch:** `wave1/actuators` (push with `GIT_TERMINAL_PROMPT=0 git push origin HEAD:wave1/actuators`)
**Owns:** `actuators/` (not the schema), `engine/sizing/`, this file.

**Goal:** a catalog of real actuators checked against official datasheets, a list of official STEP files (not downloaded), and a sizing engine that computes the torque each joint needs and checks it against the chosen actuator.

## Done
- [x] Read contracts (`docs/architecture.md`, both schemas, catalog, `spec/examples/arm.robot.json`)

## Next
- [ ] Verify MyActuator entries against official datasheets; add RMD-X6 / X10 if sourced
- [ ] Replace generic servo classes with real serial-bus servo models (keep ids `servo-30kgcm`, `servo-20kgcm`, `servo-6kgcm` valid)
- [ ] `actuators/README.md`: official STEP files and URLs (no downloads)
- [ ] `engine/sizing/`: static gravity + payload model, pose sweep, trajectory input, MuJoCo flag
- [ ] pytest with hand-computed cases
- [ ] Run on `spec/examples/arm.robot.json`; compare with the demo values

## Decisions
(filled in as made)

## Open questions
(filled in as found)

## How to verify
- `uv run spec/validate.py` passes
