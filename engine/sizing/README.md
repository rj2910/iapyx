# Actuator sizing

Works out the torque each joint of a robot spec must hold and checks it against the joint's catalog actuator.

```bash
uv run engine/sizing/size.py spec/examples/arm.robot.json
```

The script has no dependencies. It writes two files to `engine/sizing/out/` (change with `--out`) and prints a table:

- `<id>.sized.robot.json`: a copy of the spec with `required_torque_nm` filled in. The original spec is never changed, and the script refuses to write into `spec/` or `actuators/`.
- `<id>.sizing.json`: the full report.

## Model

- **Masses:** an actuator part weighs its catalog `mass_kg`. A printed part weighs `printed.grams`. A part with neither counts as 0 kg and gets a warning. `--overrides` sets `mass_kg` and `com_mm` per part.
- **Centre of mass:** if no override is given, a part with child joints has its centre of mass halfway between its own joint origin and the mean of its child joint origins. A leaf part has it at its own joint origin. Actuators on `fixed` mounts load the side they are bolted to.
- **Geometry:** `origin_mm` and `axis` are read in the robot frame at the spec's zero pose, as `spec/examples/arm.robot.json` writes them. Use `--origins relative` for specs whose origins are offsets from the parent's own joint origin.
- **Payload:** `requirements.payload_kg` goes at the end effector: the mean of the deepest non-actuator leaves under the same parent (the point between the fingers, for the arm). Legged robots (biped, humanoid) carry it on the root part. Each chain end gets the full payload. Override with `{"payload": {"part": ..., "at_mm": [...]}}`.
- **Stance:** the part fixed to the world. By default this is the root, or each `foot*` part in turn for legged robots, in single support, keeping the worst case. Each joint carries everything on its side away from the stance part, so a stance knee holds the body and a swing knee holds the shank. Set it with `--stance <label>` (repeatable).
- **Balance:** for a stance part other than the root, the stance foot is held flat on the ground and the rest of the robot moves around it. A pose counts only if the whole robot's centre of mass lies over the sole, so ankle torque can't exceed body weight times the distance from the ankle to the sole edge. Give the sole with `{"feet": {label: {"size_mm": [L, W], "center_mm": [x, y]}}}` (see `examples/biped.overrides.json`). Without it, the sole is assumed to be 0.25 × `height_mm` long, half as wide, and centred under the foot joint, with a warning. `--no-balance` turns the check off. The `zero_pose_nm` column still shows the zero pose even when it is unbalanced in single support.
- **Poses:** the zero pose, any `--poses` file (`{"poses": [{"name", "q_deg": {joint: deg}}]}`), and a sweep over every revolute joint's limits (7 samples per joint as a full grid, or seeded random samples when the grid is larger: 20 000 by default, set with `--max-poses`). Only about 9% of random biped poses are balanced, so use `--max-poses 100000` for legs: hip and knee results then settle to within a few percent. Turn the sweep off with `--no-sweep`.
- **Trajectory:** `--trajectory` takes `{"dt_s": .., "frames": [{joint: deg}, ...]}`, or frames carrying `t_s`. It adds `I·|q̈|` per joint, where I is the point-mass inertia about the joint axis and q̈ comes from finite differences. Coupling and velocity terms are ignored; use MuJoCo for those.
- **Bound:** `bound_nm` is a pose-free upper limit, Σ m·g·(path length from the joint to the mass). The sweep result can never exceed it, and it gives a quick check for robots with too many joints to sweep.
- **MuJoCo:** `uv run --with mujoco engine/sizing/size.py spec.json --mjcf robot.xml` runs `mj_inverse` over the same poses and trajectory frames, and the result replaces the static number (which stays in `static_required_nm`). MJCF joint names must match the spec's. This is meant for Wave 2, when MJCFs exist. It is tested on a one-joint pendulum only.

## Checks

- `required_torque_nm` is the worst value over all poses and stances.
- **Capacity:** by default the joint is checked against the actuator's `rated_torque_nm`, because gravity holding is continuous. Actuators with no rated value (ROBOTIS servos) fall back to `peak_torque_nm`. `--basis peak` checks against peak torque instead.
- **Margin and status:** `margin = capacity / required`. The joint passes if `margin ≥ requirements.torque_margin_target` (default 1.5).
- **Suggestion:** `suggestion` is the lightest catalog actuator that passes (`--verified-only` limits it to verified entries). It does not re-run sizing with that actuator's own mass.
- **Prismatic joints** are reported as axial force and marked `not_sized`: grip force and transmission ratio are not in the spec.
- Joints with no gravity load in any pose (a vertical yaw axis) get a note: size them with a trajectory or MuJoCo.
- `--strict` makes the script exit with status 1 if any joint fails.

## Tests

```bash
uv run --with pytest --with mujoco pytest engine/sizing/tests
```

The tests use hand-computed cases: pendulum at 0°, 30° and 90°, a limit sweep that finds the horizontal worst case, a two-link arm with payload, the centre-of-mass rule, margin pass/fail and the suggestion, re-rooting on a stance foot, a stance foot kept flat while the body tilts, the balance filter capping ankle torque at the sole edge, the default footprint, the inertia term of a trajectory, relative versus world origins, the bound on the arm example, the CLI never touching the spec, and MuJoCo against the static result. The MuJoCo test is skipped if MuJoCo is not installed.
