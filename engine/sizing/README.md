# Actuator sizing

Works out the torque each joint of a robot spec must hold and checks it against the joint's catalog actuator.

```bash
uv run engine/sizing/size.py spec/examples/arm.robot.json
```

The script has no dependencies. It writes two files to `engine/sizing/out/` (change with `--out`) and prints a table:

- `<id>.sized.robot.json`: a copy of the spec with `required_torque_nm` filled in. The original spec is never changed, and the script refuses to write into `spec/` or `actuators/`.
- `<id>.sizing.json`: the full report, in the stable format described under [Report format](#report-format).

Results and recommendations for the example robots are in [REPORT.md](REPORT.md).

## Model

- **Masses:** in order of precedence, a part weighs its `--overrides` mass, its spec `mass_kg` (spec 0.2), its catalog actuator's `mass_kg`, or its `printed.grams`. A part with none of these counts as 0 kg and gets a warning. If `estimates.total_mass_kg` is larger than the sum, the printed parts are scaled up to match, so the missing fasteners, wiring and infill are spread over the structure. The report records the scale; `--mass parts` turns this off.
- **Actuators:** a joint's actuator is `joint.actuator`, or else the catalog id of the part that `drives` it (spec 0.2). A disagreement between the two gets a warning.
- **Centre of mass:** if no override is given, a part with child joints has its centre of mass halfway between its own joint origin and the mean of its child joint origins. A leaf part has it at its own joint origin. Actuators on `fixed` mounts load the side they are bolted to.
- **Geometry:** `origin_mm` and `axis` are in the robot root frame in the built pose (spec 0.2). Prismatic travel comes from `limits_mm`; `limits_deg` is still accepted for 0.1 specs. `--origins relative` reads origins as offsets from the parent's own joint origin.
- **Payload:** `requirements.payload_kg` goes at the end effector: the mean of the deepest non-actuator leaves under the same parent (the point between the fingers, for the arm). Legged robots (biped, humanoid) carry it on the root part. Each chain end gets the full payload. Override with `{"payload": {"part": ..., "at_mm": [...]}}`.
- **Stance:** the part fixed to the world. By default this is the root, or each `foot*` part in turn for legged robots, in single support, keeping the worst case. Each joint carries everything on its side away from the stance part, so a stance knee holds the body and a swing knee holds the shank. Set it with `--stance <label>` (repeatable).
- **Balance:** for a stance part other than the root, the stance foot is held flat on the ground and the rest of the robot moves around it. A pose counts only if the whole robot's centre of mass lies over the sole, so ankle torque can't exceed body weight times the distance from the ankle to the sole edge. Give the sole with `{"feet": {label: {"size_mm": [L, W], "center_mm": [x, y]}}}` (see `examples/biped.overrides.json`). Without it, the sole is assumed to be 0.25 × `height_mm` long, half as wide, and centred under the foot joint, with a warning. `--no-balance` turns the check off. The `zero_pose_nm` column still shows the zero pose even when it is unbalanced in single support.
- **Poses:** the zero pose, any `--poses` file (`{"poses": [{"name", "q_deg": {joint: deg}}]}`), and a sweep over every revolute joint's limits (7 samples per joint as a full grid, or seeded random samples when the grid is larger: 20 000 by default, set with `--max-poses`). Only about 9% of random biped poses are balanced, so use `--max-poses 100000` for legs: hip and knee results then settle to within a few percent. Turn the sweep off with `--no-sweep`.
- **Realistic poses (`--pose-set`):** named contact poses: `{"cop_excursion": 0.8, "poses": [{"name", "contact": ["foot_left", "foot_right"], "q_deg", "balance": "auto"}]}`.
  - The root (pelvis) stays upright and fixed. Each foot in contact must be flat, at the same height as the other, with its CoP inside the sole; otherwise the pose is reported invalid and not counted.
  - Ground forces are vertical at each foot's CoP. In double support the weight is split between the feet by moment balance, and both CoPs shift together under the CoM.
  - A single-support pose with `"balance": "auto"` leans the stance leg: ankle roll and pitch by (a, b), hip roll and pitch by (−a, −b), solved by Newton's method so the CoM sits over the sole centre.
  - With `cop_excursion` > 0, each single-support pose is also evaluated with the CoP moved that fraction of the half-sole to the toe, heel and both edges (`<name>@cop_toe` and so on). The ground force then carries the inverted-pendulum horizontal part W·(c − p)/z_c. This is the effort a balancing robot needs.
  - Leg joints are loaded from the foot side (ground force minus the masses below the joint); every other joint holds what hangs from it.
  - Example: [`poses/biped.realistic.json`](poses/biped.realistic.json).
- **Envelope versus realistic:** both are always reported. `required_torque_nm` comes from the realistic set when one is given, otherwise from the envelope. `--required` chooses explicitly.
- **Trajectory:** `--trajectory` takes `{"dt_s": .., "frames": [{joint: deg}, ...]}`, or frames carrying `t_s`. It adds `I·|q̈|` per joint, where I is the point-mass inertia about the joint axis and q̈ comes from finite differences. Coupling and velocity terms are ignored; use MuJoCo for those.
- **Bound:** `bound_nm` is a pose-free upper limit, Σ m·g·(path length from the joint to the mass). The sweep result can never exceed it, and it gives a quick check for robots with too many joints to sweep.
- **MuJoCo:** `uv run --with mujoco engine/sizing/size.py spec.json --mjcf robot.xml` runs `mj_inverse` over the same poses and trajectory frames, and the result replaces the static number (which stays in `static_required_nm`). MJCF joint names must match the spec's. This is meant for Wave 2, when MJCFs exist. It is tested on a one-joint pendulum only.

## MuJoCo cross-check and CAD inertials

- `--inertials-from sim/<id>/<id>.xml` replaces the engine's point-mass estimate with the MJCF bodies' masses and centres of mass, which `sim/build.py` takes from the CAD solids. Each body becomes a point mass at its centre of mass; for static loads that is exact. If `estimates.total_mass_kg` is larger, every body is scaled up to it (turn this off with `--mass parts`). Body names must be part labels, and link frames must be parallel to the root frame, as `sim/README.md` specifies.
- `mujoco_check.py` (needs `mujoco` and `numpy`, declared in its PEP 723 header) runs the same poses through MuJoCo and compares joint by joint. It writes `out/<id>.mujoco_check.json`, or `out/<id>.mujoco_check.mjcf-inertials.json` with `--engine-inertials`.
  - **Fixed base:** `mj_inverse` at zero velocity and acceleration, over the zero pose and 2000 seeded random poses.
  - **Floating base:** every pose of the pose set, with ground forces from MuJoCo's own centre of mass, applied at the CoP through the foot Jacobian. The joint torque is `qfrc_inverse − Jᵀ F`.
  - Contacts, limits and equality constraints are switched off: the static model has none of them.

```bash
uv run engine/sizing/mujoco_check.py spec/examples/arm.robot.json sim/arm/arm.xml
uv run engine/sizing/mujoco_check.py spec/examples/biped.robot.json sim/biped/biped.xml \
    --overrides engine/sizing/examples/biped-rev.overrides.json --pose-set engine/sizing/poses/biped.realistic.json
```

- **Sign convention:** `poses[].torques_nm` in the report is the holding torque the actuator applies, with the same sign as MuJoCo's `qfrc_inverse`.

## Checks

- `required_torque_nm` is the worst value over all poses and stances.
- **Capacity:** by default the joint is checked against the actuator's `rated_torque_nm`, because gravity holding is continuous. Actuators with no rated value (ROBOTIS servos) fall back to `peak_torque_nm`. `--basis peak` checks against peak torque instead.
- **Margin and status:** `margin = capacity / required`. The joint passes if `margin ≥ requirements.torque_margin_target` (default 1.5).
- **Recommendation:** `recommended.id` keeps the current actuator if it passes, otherwise picks the lightest verified actuator that passes, or the lightest unverified one if no verified actuator passes. `recommended.reason` explains the pick. `covers_envelope` says whether the pick also holds the envelope torque on rated, and `envelope_option` is the lightest verified actuator that would. Sizing is not re-run with the recommended actuator's own mass.
- **Prismatic joints** are reported as axial force and marked `not_sized`: grip force and transmission ratio are not in the spec.
- Joints with no gravity load in any pose (a vertical yaw axis) get a note: size them with a trajectory or MuJoCo.
- `--strict` makes the script exit with status 1 if any joint fails.

## Tests

```bash
uv run --with pytest --with mujoco pytest engine/sizing/tests
```

The tests use hand-computed cases: pendulum at 0°, 30° and 90°, a limit sweep that finds the horizontal worst case, a two-link arm with payload, the centre-of-mass rule, margin pass/fail and the suggestion, re-rooting on a stance foot, a stance foot kept flat while the body tilts, the balance filter capping ankle torque at the sole edge, the default footprint, double support splitting the weight, a hand-computed knee in a squat, single support matching the stance formula after automatic balancing, invalid poses rejected, CoP excursion at the toe, the report schema, the inertia term of a trajectory, relative versus world origins, the bound on the arm example, the CLI never touching the spec, and MuJoCo against the static result. The MuJoCo test is skipped if MuJoCo is not installed.

## Report format

`out/<id>.sizing.json` is `daedalus-sizing` format version `1.0`, defined by [`sizing-report.schema.json`](sizing-report.schema.json); the tests validate against it. Adding fields keeps `1.x`; renaming or removing one bumps the major version. Output is deterministic (seeded sweep, no timestamps), so re-running it gives an identical file. Paths in `inputs` are relative to the repo.

The portal mostly needs `joints[]`:

| Field | Meaning |
|---|---|
| `joint`, `type`, `actuator` | Spec joint name, `revolute` or `prismatic`, catalog id |
| `required_torque_nm` | Torque the joint must hold (N·m); `null` for prismatic joints |
| `required_source` | `realistic`, `envelope` or `mujoco` |
| `envelope.torque_nm`, `envelope.pose`, `envelope.q_deg` | Worst case over the limit sweep and its pose |
| `realistic.torque_nm`, `realistic.pose` | Worst case over the named poses (`null` without a pose set) |
| `capacity.value_nm`, `capacity.basis`, `capacity.verified` | What the current actuator gives, on which basis, and whether it is verified |
| `margin`, `peak_margin` | Capacity / required (`null` when nothing is required) |
| `status` | `pass`, `fail`, `no_actuator` or `not_sized` |
| `recommended.id`, `recommended.reason` | Suggested actuator and why |
| `note` | For example: no gravity load, size from a motion |

Top level:

- `summary`: pass and fail counts, and `failing_joints`.
- `poses[]`: each realistic pose with its validity, ground forces and per-joint signed torques.
- `mass`: parts, estimate and the mass used.
- `settings`, `warnings`.

