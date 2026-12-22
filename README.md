# iapyx: motor sizing and the actuator catalog for the Daedalus robots

> **Think of it as Iapyx the healer, who knew exactly how strong each patient was.** He measures every muscle before
> it is asked to lift.

iapyx is layer 3 (design tools) of the Daedalus repo family; [ariadne](https://github.com/rj2910/ariadne) is the
index. It works out the torque every joint of a robot spec must hold, over the zero pose, a sweep of joint limits and
named realistic poses, and checks it against the joint's motor in the actuator catalog. Target: **1.5× rated torque
on every joint.**

> [!NOTE]
> **Iteration 1.** `humanoid_streamlined` is designed and checked in simulation only; nothing has been built. The
> catalog numbers were read from makers' pages on one day. Don't use these margins to make safety decisions about a
> real robot without checking the source files.

## Where things stand (`humanoid_streamlined`)

All 31 sized joints pass. The knee is the tightest: **1.503× (left), 1.501× (right)** of a 1.5× target, with a
MyActuator RMD-X10-P20-200-E (60 N·m rated) holding about 40 N·m. Hip roll uses an RH-25 harmonic (1.73×). Any mass
added to the robot has to come out somewhere else.

## What is in it

| Path | What it is |
|---|---|
| `engine/sizing/` | The engine (`sizing.py`, no dependencies), the CLI (`size.py`), the MuJoCo cross-check, poses, overrides, recorded reports (`out/`), report schema, tests. Its own [README](engine/sizing/README.md) explains the model. |
| `actuators/catalog.json` | Every motor and servo a spec may name: rated and peak torque, speed, mass, mounting, with `sources` and `verified`. [README](actuators/README.md) says how each number was read. |
| `docs/progress/wave1-actuators.md` | The write-up of the catalog research. |
| `engine/ankle/rsu.py` | Parallel-ankle (RSU) kinematics, imported by the sizing for the crank motors. [theseus](https://github.com/rj2910/theseus) owns the runtime copy. |
| `spec/examples/*.robot.json` | Two robot specs the tests and CI size. Inputs only: they belong to Daedalus, the schema to [minos](https://github.com/rj2910/minos). |
| `tools/check_margins.py` | Re-runs a robot's sizing and compares margins with the recorded report. |
| `tools/sync_from_daedalus.py` | Brings Daedalus's edits to these paths over unchanged and rewrites `PROVENANCE.json`. |

Every file except `tools/`, `.github/`, this README, `LICENSE` and `PROVENANCE.json` came from
[rj2910/Daedalus](https://github.com/rj2910/Daedalus) with its history (`git filter-repo`): `git log` reaches back
to the Wave 0 contracts on 2026-12-13. `PROVENANCE.json` names the Daedalus commit of the last sync.

## Use

```bash
uv run engine/sizing/size.py spec/examples/humanoid_streamlined.robot.json \
    --overrides engine/sizing/examples/humanoid_streamlined.overrides.json \
    --pose-set engine/sizing/poses/humanoid_streamlined.realistic.json --out /tmp/sizing
```

The paths are the same as in Daedalus, so a copy of `engine/sizing/` dropped into Daedalus runs unchanged.

## Checks

```bash
uv run --python 3.12 --with pytest --with jsonschema --with mujoco --with numpy pytest -q engine   # 42 tests
uv run tools/check_margins.py                        # iapyx's inputs vs iapyx's record, about 30 s
uv run tools/check_margins.py --root ../Daedalus     # Daedalus's inputs and record, iapyx's engine
```

`check_margins.py` fails if a joint is below 1.5×, a joint's motor or status changed, a margin under 3× moved by more
than 0.02, or the knee isn't 1.503×. CI (`.github/workflows/check.yml`) runs the tests and both checks on every push,
weekly, and on demand against any Daedalus ref, and warns when iapyx's files differ from Daedalus's.

## Keeping in step with Daedalus

Until Daedalus consumes iapyx, sizing changes are still made in Daedalus. After one lands:

```bash
uv run tools/sync_from_daedalus.py ../Daedalus      # default ref: claude/streamlined-strength-pages-256158
git diff --stat && uv run tools/check_margins.py
```

Pending: the knee-margin pose changes decided in Daedalus PR #18 (5° more lean in the deep squat, no cover allowance
above the knee). They are not applied here. The next sync brings them, and the knee's expected margin moves with
them.

Known drift: Daedalus's recorded `out/humanoid_streamlined.sizing.json` was computed at 48.38 kg; the spec now
gives 48.45 kg. Re-running moves margins by up to 0.01 (the knee stays 1.503×). The record is left as Daedalus has
it; regenerating it belongs in Daedalus.

## Licence

MIT, as Daedalus. See [LICENSE](LICENSE).
