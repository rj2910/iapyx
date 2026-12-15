# Sizing report (Wave 2, spec 0.2)

All loads are **static**: gravity, payload and balance, with no acceleration or impact. Margins are against the actuator's **rated (continuous)** torque, with a target of 1.5×. Results are in `engine/sizing/out/<id>.sizing.json` ([format](README.md#report-format)). Regenerate them with the commands at the end.

## Biped (spec `biped`, 25.6 kg)

**Mass.** The parts in the spec add up to 23.3 kg. The engine scales the printed parts ×1.49 to reach the spec's `estimates.total_mass_kg` of 25.6 kg.

**Integration's numbers.** Integration measured the knee at 1.23×, ankle pitch at 0.39× and ankle roll at 0.09×. Those came from the Wave 1 engine before the balance fix, which counted poses with the whole body cantilevered outside the standing foot (for example ankle roll at 118 N·m). The foot-planted sweep now keeps the foot flat and counts a pose only if the centre of mass is over the sole. Even so, its worst cases are poses a walking robot never holds: single-leg stance with the knee at 135° and the ankle at −40°, or the body hinged −110° at the hip.

**Realistic set.** [`poses/biped.realistic.json`](poses/biped.realistic.json) has 13 poses:
- standing
- squats with the knee at 60° and 90°
- single-leg stance on each side, with the stance knee straight and at 30°
- walking keyframes: heel strike (double support), mid-stance and terminal stance, for each side

The pelvis stays upright and the feet stay flat. In double support the weight is split between the feet by moment balance. Single-support poses are balanced automatically: the stance ankle and hip roll and pitch lean the body by about 11° so the centre of mass is over the sole.

Each single-support pose is also checked with the centre of pressure (CoP) moved to 80% of the half-sole towards the toe, heel and both edges. The ground force then includes the horizontal force of an inverted pendulum. This is the ankle and hip effort a robot needs to balance itself. All 45 poses are valid: within joint limits, CoP inside the soles, feet flat and level.

| Joint | Envelope N·m (pose) | Realistic N·m (pose) | Current: rated N·m, margin | Recommended | Why |
|---|---|---|---|---|---|
| hip_yaw | 43.6–44.3 (sweep) | 6.5 (single leg, CoP at toe) | X8-120: 43, 6.6× | **X6-60** | 20 N·m rated is 3.1× the realistic load and saves 0.58 kg per leg. The yaw axis carries almost no gravity load; turning torque needs a trajectory. |
| hip_roll | 48.5–49.9 | 31.3 (single leg, knee 30°, CoP at outer edge) | X8-120: 43, **1.38× fail** | **X10-200** | 60 N·m gives 1.92× and also covers the envelope (1.2×), for +0.24 kg. |
| hip_pitch | 42.5–43.1 | 11.5 (terminal stance, CoP at heel) | X12-320: 85, 7.4× (unverified) | **X10-200** | Verified, 5.2× realistic, 1.4× envelope, saves 0.73 kg. Keeps headroom for the humanoid torso (workstream H), which adds hip-pitch load. |
| knee | 49.9–50.0 | 11.3 (squat, knee 90°) | X12-320: 85, 7.5× (unverified) | **X10-200** | Verified, 5.3× realistic, 1.2× envelope, saves 0.73 kg. The X6-60 (1.8×) is too close for walking dynamics and the added torso. |
| ankle_pitch | 35.1 | 22.5 (single leg, CoP at toe) | X8-120: 43, 1.91× | **keep X8-120** | Passes. The X6-60 would give only 0.89×. |
| ankle_roll | 13.8 | 9.9 (single leg, CoP at outer edge) | X4-36-L: 10.5, **1.06× fail** | **X6-60** | 20 N·m gives 2.0× and covers the envelope, for +0.46 kg per foot. The X4-36-L only works if the controller keeps the CoP within about 55% of the half-width. |

Net effect of the recommendations: every leg actuator is verified (no X12-320), the robot is about **2.7 kg lighter** (−1.34 kg per leg), and every joint has at least 1.9× on rated torque in the realistic set. The engine's own `recommended` field in the JSON uses a simpler rule (keep the current actuator if it passes, otherwise the lightest verified one that passes). This table adds judgement for walking dynamics and the coming torso. The loads were computed with the current actuators. The recommended set is lighter overall, so most loads drop when re-sized; check again once B2 updates the spec.

### Revised legs (wave2/biped-rev @1938548, not yet on feat/portal-ui)

Workstream B2 applied most of the recommendations: X10-200 at hip pitch and knee, X6-60 at ankle roll, and a spherical hip. The sole is now centred 25 mm behind the ankle, and the mass is 23.5 kg. Same pose set; sole from [`examples/biped-rev.overrides.json`](examples/biped-rev.overrides.json). All 45 poses are valid.

| Joint | Envelope N·m | Realistic N·m (pose) | Actuator, rated margin | Status |
|---|---|---|---|---|
| hip_yaw | 36.6–38.4 | 6.4 (single leg, knee 30°, CoP at heel) | X8-120, 6.75× | pass (X6-60 would give 3.1×) |
| hip_roll | 37.4–40.4 | 27.1 (single leg, knee 30°, CoP at edge) | X8-120, **1.59×** | pass, tightest joint |
| hip_pitch | 35.5–36.5 | 14.7 (mid-stance, CoP at toe) | X10-200, 4.1× | pass |
| knee | 56.0–56.5 | 15.6 (single leg, knee 30°, CoP at heel) | X10-200, 3.9× | pass (envelope 1.06×) |
| ankle_pitch | 30.9–31.0 | 17.4 (single leg, CoP at heel) | X8-120, 2.5× | pass |
| ankle_roll | 12.7 | 8.7 (single leg, CoP at edge) | X6-60, 2.3× | pass |

B2 reported hip yaw at 1.23–1.31×, hip roll at 1.27× and knee at 1.43×. Those came from the Wave 1 engine (3f6669d), which has no realistic set and uses the balanced envelope only. They are close to the envelope column here.

## Humanoid (spec `humanoid` on feat/portal-ui @b660b70, 36.1 kg)

**Mass.** Parts add up to 32.85 kg, and the printed parts are scaled ×1.45 to the spec's 36.1 kg estimate. The payload (1 kg) goes in **each** gripper.

**Feet.** The feet come from `biped.py`: 220 × 110 mm, centred 25 mm behind the ankle ([`examples/humanoid.overrides.json`](examples/humanoid.overrides.json); positions are relative to the foot joint now).

**Pose set.** [`poses/humanoid.realistic.json`](poses/humanoid.realistic.json) is the biped set with the arms hanging, plus:
- standing with forearms forward (carry)
- arms straight forward
- arms out to the sides
- a deep squat reaching down to pick up
- a half squat carrying
- walking mid-stance while carrying
- head tilted fully down

The usual 80% CoP shift applies. All 61 poses are valid.

| Joint | Envelope N·m | Realistic N·m (pose) | Current, rated margin | Recommendation |
|---|---|---|---|---|
| hip_yaw | 60.0 | 7.5 (single leg, knee 30°) | X10-200, 8.0× | keep (X6-60 would give 2.7×) |
| hip_roll | 65.6 | 41.9 (walking while carrying, CoP at edge) | X10-200, **1.43× fail** | **RH-25** (108 rated, 2.6×, +0.78 kg). Or keep the X10-200 and limit the sideways CoP shift to about 75% of the half-width when carrying. |
| hip_pitch | 82.7 | 18.0 (heel strike) | X10-200, 3.3× | keep |
| knee | 94.6 | 38.4 (single leg, knee 30°, CoP at heel) | X10-200, 1.56× | keep: tight, and the first joint to check with a gait trajectory |
| ankle_pitch | 50.4 | 32.1 (walking while carrying, CoP at heel) | X8-120, **1.34× fail** | **X10-200** (60 rated, 1.87×, +0.24 kg) |
| ankle_roll | 20.6 | 14.8 (walking while carrying, CoP at edge) | X6-60, **1.35× fail** | **X8-120** (43 rated, 2.9×, +0.58 kg), or keep the X6-60 and limit the sideways CoP shift to about 72% of the half-width |
| waist_yaw | 18.6 | 0 (vertical axis) | X6-60 | keep; size from a turning motion |
| shoulder_pitch | 10.9 | 10.9 (arms forward, 1 kg each) | X6-60, 1.84× | keep |
| shoulder_roll | 7.8 | 7.8 (arms out to the sides) | X6-60, 2.6× | keep |
| shoulder_yaw | 3.2 | ≈0 | X4-36-L, ≫ | keep |
| elbow | 3.2 | 3.2 (carry) | X4-36-L, 3.3× | keep |
| wrist_roll | ≈0 | ≈0 | STS3250 | keep |
| neck_pitch | 0.22 | 0.21 (looking down) | STS3250, 7.5× | keep (an STS3215 would do) |
| gripper slides | not sized | | | grip force is not in the spec |

The three failures all come from the same case: walking while carrying 2 kg in front, with the CoP pushed to the edge of the sole. The legs-only biped passes all of them, so the arms and payload are what push them over.

## Hand and face actuator candidates (catalog additions)

| id | Use | Torque | Speed | Mass | Size (mm) | Interface | Source |
|---|---|---|---|---|---|---|---|
| `feetech-scs0009` | finger | 0.226 N·m stall, 0.069 rated @6 V | 0.10 s/60° | 13.2 g | 23.2 × 12.1 × 25.25 | TTL bus, potentiometer | feetechrc.com |
| `feetech-sts3032` | thumb and strong fingers | 0.441 N·m stall, 0.147 rated @6 V | 0.09 s/60° | 20 g | 32 × 12 × 27.5 | TTL bus, coreless, 12-bit | feetechrc.com |
| `towerpro-mg90s` | face, baseline | 0.177 N·m @4.8 V (0.216 @6.6 V) | 0.10 s/60° @4.8 V | 13.4 g | 22.8 × 12.2 × 28.5 | PWM | towerpro.com.tw |
| `kst-x08h-plus` | face, quiet | 0.373 N·m @6 V, 0.475 @7.4 V | 0.15 / 0.12 s/60° | 9 g | 23.5 × 8 × 16.8 | PWM 333 Hz, coreless | kstservos.com |
| `savox-sh-0257mg-plus` | face, digital | 0.216 N·m @6 V | 0.09 s/60° | 14 g | 22.8 × 12.0 × 25.4 | PWM, soft start, official STEP | savox-servo.com |

- **Six servos per palm:** the two hand servos share one TTL bus, so six of them need one cable per hand. Six SCS0009 weigh 79 g; a mix of four SCS0009 and two STS3032 weighs 93 g.
- **Hands not sized yet:** the hand joints are not in the humanoid spec yet. Sizing them needs fingertip force and tendon or linkage ratios.
- **Linear actuators:** the Actuonix PQ12 and L12 are not in the catalog. actuonix.com blocks automated access, and the schema has no linear kind or force field.

## Two arms (spec `bimanual`, 1.24 kg, 0.2 kg per hand) and the single arm (spec `arm`, 0.53 kg, 0.25 kg payload)

These arms have fixed bases, so the sweep over joint limits is the realistic case. The worst case is the arm stretched out horizontally with its payload.

| Joint | Two arms N·m | Arm N·m | Current: rated N·m, margin (two arms / arm) | Recommended | Why |
|---|---|---|---|---|---|
| shoulder_pitch | 1.11 | 1.22 | STS3215 12 V: 0.98, **0.88× / 0.81× fail** | **Feetech STS3250** | Rated 1.57 N·m gives 1.41× / 1.29× (4.4× / 4.0× on stall), with the same body and bus as the STS3215. It is just under the 1.5× target; reaching it needs about 6% (two arms) or 14% (arm) less reach × payload, or a 1.2:1 belt (1.70× / 1.55×). The engine's automatic pick (X4-36-L) works but means a different bus and 24 V. |
| elbow_pitch | 0.56 | 0.57 | STS3215 7.4 V: 0.64, **1.14× / 1.12× fail** | **STS3215 12 V** (`servo-30kgcm`) | 0.98 N·m gives 1.74× / 1.71× at the same weight, and puts the whole arm on one 12 V bus. |
| wrist_pitch | 0.20 | 0.14 | XL330-M288: 0.52 stall, 2.6× / 3.8× | keep | ROBOTIS publishes stall torque only. It is a 5 V servo: it needs its own supply next to the 12 V Feetech bus. |
| shoulder_yaw, base_yaw, wrist_roll | ≈0 | ≈0 | | keep | Vertical or roll axes carry no gravity load. Size them from a motion (trajectory or MuJoCo). |
| finger slides | not sized | not sized | | | Grip force is not in the spec. |

## MuJoCo cross-check

I ran workstream S's MJCFs (`wave2/sim-export` @4b0f1a1) through `mujoco_check.py` on the same poses. The MJCF masses equal the engine's (arm 0.528 kg, two arms 1.243 kg, legs 21.375 kg). The payload is off, because the MJCFs have none. Results are in `out/<id>.mujoco_check*.json`.

| Robot | Poses | Engine's own mass estimate vs MuJoCo | With `--inertials-from` (CAD centres of mass) |
|---|---|---|---|
| arm | 2001 random poses within limits | shoulder −1.0%, elbow −3.2%; every joint within 0.004 N·m | 0.000 N·m |
| two arms | 2001 | shoulder −1.3%, elbow −4.2%; every joint within 0.005 N·m | 0.000 N·m |
| legs (revised, 1938548) | the 45 realistic poses | hip yaw +4.4%, hip roll +3.9%, hip pitch +8.3%, **knee −11.0%**, ankle pitch −4.3%, ankle roll −1.2%; worst single pose off by 2.8 N·m (hip pitch) | ≤0.0005 N·m |

- **The maths is right:** with the CAD's masses and centres of mass, the engine reproduces MuJoCo's inverse dynamics to rounding, both for the fixed arms and for the standing legs (ground forces, CoP shift, inverted-pendulum force).
- **The mass estimate is the weak point:** each part's mass sits at its link midpoint, which places the legs' centre of mass up to 30 mm off. That gives the ±11% above and an underestimate at the knee. For the arms the estimate is good to a few percent.
- **What I recommend:** once `sim/` is on `feat/portal-ui`, size legged robots with `--inertials-from sim/<id>/<id>.xml`, as long as the MJCF was built from the current spec. (The biped MJCF on feat/portal-ui is still the older build: legs at ±100 mm against ±110 in the spec.) Re-run on the revised legs with CAD centres of mass (scaled to 23.5 kg), all joints pass the realistic set:

| Joint | Realistic N·m (point masses) | Realistic N·m (CAD centres of mass) | Actuator, rated margin |
|---|---|---|---|
| hip_yaw | 6.4 | 5.8 | X8-120, 7.4× |
| hip_roll | 27.1 | 25.9 | X8-120, **1.66×** |
| hip_pitch | 14.7 | 13.0 | X10-200, 4.6× |
| knee | 15.6 | 17.6 | X10-200, 3.4× |
| ankle_pitch | 17.4 | 18.0 | X8-120, 2.4× |
| ankle_roll | 8.7 | 8.8 | X6-60, 2.3× |

- **Stale spec copy on S's branch:** `wave2/sim-export` carries the old Wave 1 biped spec (`spec/examples/biped.robot.json`), but its `biped.xml` was built from the revised legs. I compared against `wave2/biped-rev` @1938548, whose joint origins and masses match the MJCF exactly.

## Not covered yet

- **Dynamics:** joint accelerations, foot impacts and the motor's torque-speed curve. Run `--trajectory` with workstream E2's gait; MJCFs now exist (see the cross-check above). The 1.5× static target is a placeholder until then.
- **Humanoid:** a torso and arms on the pelvis will raise hip and knee loads. Re-run with `spec/examples/humanoid.robot.json` and a humanoid pose set when workstream H delivers.
- **Unverified entries:** the X12-320 and RH-32 are still not on myactuator.com.

## Commands

```bash
uv run engine/sizing/size.py spec/examples/arm.robot.json
uv run engine/sizing/size.py spec/examples/bimanual.robot.json
uv run engine/sizing/size.py spec/examples/biped.robot.json --overrides engine/sizing/examples/biped.overrides.json \
    --pose-set engine/sizing/poses/biped.realistic.json --max-poses 100000
uv run engine/sizing/size.py spec/examples/humanoid.robot.json --overrides engine/sizing/examples/humanoid.overrides.json \
    --pose-set engine/sizing/poses/humanoid.realistic.json --max-poses 100000
uv run --with pytest --with mujoco --with numpy --with jsonschema pytest engine/sizing/tests   # 24 tests
```
