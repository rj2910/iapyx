"""Hand-computed checks for the sizing engine.

    uv run --with pytest pytest engine/sizing/tests
"""
import copy
import json
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import sizing  # noqa: E402

ROOT = HERE.parents[2]
G = sizing.G

CATALOG = {
    "small": {"id": "small", "peak_torque_nm": 3.0, "rated_torque_nm": 1.0, "mass_kg": 0.05, "verified": True},
    "big": {"id": "big", "peak_torque_nm": 30.0, "rated_torque_nm": 10.0, "mass_kg": 0.5, "verified": True},
    "huge_unverified": {"id": "huge_unverified", "peak_torque_nm": 300.0, "mass_kg": 0.4, "verified": False},
}


def part(label, grams=None, layer="links"):
    p = {"label": label, "layer": layer}
    if grams is not None:
        p["printed"] = {"grams": grams}
    return p


def joint(name, parent, child, origin, axis=(0, 1, 0), type="revolute", limits=None, actuator=None):
    j = {"name": name, "type": type, "parent": parent, "child": child, "axis": list(axis), "origin_mm": list(origin)}
    if limits:
        j["limits_deg"] = list(limits)
    if actuator:
        j["actuator"] = actuator
    return j


def spec(parts, joints, payload=0.0, morphology="arm", margin=1.5):
    return {"spec_version": "0.1", "id": "t", "name": "t", "morphology": morphology,
            "requirements": {"payload_kg": payload, "torque_margin_target": margin},
            "parts": parts, "joints": joints, "assets": {"cad_module": "x"}}


def pendulum(limits=None, axis=(0, 1, 0)):
    """1 kg point mass 100 mm along +X from a pitch joint at the origin."""
    s = spec([part("base"), part("link", 1000)], [joint("pitch", "base", "link", (0, 0, 0), axis, limits=limits, actuator="small")])
    return s, {"parts": {"link": {"com_mm": [100, 0, 0]}}}


def test_pendulum_zero_pose():
    s, ov = pendulum()
    m = sizing.build_model(s, CATALOG, ov)
    # tau = m g r = 1 * 9.81 * 0.1
    assert sizing.joint_loads(m, {})["pitch"]["torque_nm"] == pytest.approx(0.981)


def test_pendulum_rotated_90_has_no_torque():
    s, ov = pendulum()
    m = sizing.build_model(s, CATALOG, ov)
    # +90 deg about +Y takes +X to -Z: mass hangs straight down
    assert sizing.joint_loads(m, {"pitch": math.pi / 2})["pitch"]["torque_nm"] == pytest.approx(0.0, abs=1e-12)
    # +30 deg: lever arm 0.1 cos 30
    assert abs(sizing.joint_loads(m, {"pitch": math.radians(30)})["pitch"]["torque_nm"]) == pytest.approx(0.981 * math.cos(math.radians(30)))


def test_sweep_finds_horizontal_worst_case():
    s, ov = pendulum(limits=(-90, 90))
    s["parts"][1]["printed"]["grams"] = 1000
    ov["parts"]["link"]["com_mm"] = [0, 0, 100]  # zero pose: straight up, no torque
    m = sizing.build_model(s, CATALOG, ov)
    r = sizing.size(m, CATALOG)
    row = r["joints"][0]
    assert row["zero_pose_nm"] == pytest.approx(0.0, abs=1e-12)
    assert row["required_torque_nm"] == pytest.approx(0.981, rel=1e-4)  # reached at +-90
    assert row["bound_nm"] == pytest.approx(0.981)


def two_link(payload=0.25):
    """Shoulder at 0, elbow at 200 mm; upper link 1 kg (midpoint 100 mm), forearm 0.5 kg ending in a
    hand at 300 mm (hand origin = payload point)."""
    s = spec(
        [part("base"), part("upper", 1000), part("fore", 500), part("hand", 0, layer="gripper")],
        [joint("shoulder", "base", "upper", (0, 0, 0), actuator="big"),
         joint("elbow", "upper", "fore", (200, 0, 0), actuator="small"),
         joint("wrist_fix", "fore", "hand", (300, 0, 0), type="fixed")],
        payload=payload)
    return s


def test_two_link_with_payload_and_com_rule():
    s = two_link()
    m = sizing.build_model(s, CATALOG, {"parts": {"hand": {"mass_kg": 0.0}}})
    # COM rule: upper -> midpoint of (0) and (200) = 100 mm; fore -> midpoint of 200 and 300 = 250 mm
    coms = {x.label: x.com for x in m.masses if x.what == "part"}
    assert coms["upper"] == pytest.approx((0.1, 0, 0))
    assert coms["fore"] == pytest.approx((0.25, 0, 0))
    pay = [x for x in m.masses if x.what == "payload"]
    assert len(pay) == 1 and pay[0].com == pytest.approx((0.3, 0, 0)) and pay[0].label == "fore"
    loads = sizing.joint_loads(m, {})
    # shoulder: 9.81 * (1*0.1 + 0.5*0.25 + 0.25*0.3) = 9.81 * 0.3 = 2.943
    assert loads["shoulder"]["torque_nm"] == pytest.approx(2.943)
    # elbow: 9.81 * (0.5*0.05 + 0.25*0.1) = 9.81 * 0.05 = 0.4905
    assert loads["elbow"]["torque_nm"] == pytest.approx(0.4905)


def test_margin_pass_fail_and_suggestion():
    s = two_link()
    m = sizing.build_model(s, CATALOG, {"parts": {"hand": {"mass_kg": 0.0}}})
    vo = sizing.Options(sweep=False, verified_only=True)
    r = sizing.size(m, CATALOG, opts=vo)
    rows = {x["joint"]: x for x in r["joints"]}
    # shoulder needs 2.943; big rated 10 -> margin 3.398 pass
    assert rows["shoulder"]["margin"] == pytest.approx(10 / 2.943, abs=1e-3)
    assert rows["shoulder"]["status"] == "pass"
    # elbow needs 0.4905; small rated 1.0 -> 2.039 pass; lightest passing is small
    assert rows["elbow"]["status"] == "pass" and rows["elbow"]["recommended"]["id"] == "small"
    # with a 3x target the elbow fails (2.04 < 3) and big becomes the suggestion
    s3 = copy.deepcopy(s)
    s3["requirements"]["torque_margin_target"] = 3.0
    m3 = sizing.build_model(s3, CATALOG, {"parts": {"hand": {"mass_kg": 0.0}}})
    rows3 = {x["joint"]: x for x in sizing.size(m3, CATALOG, opts=vo)["joints"]}
    assert rows3["elbow"]["status"] == "fail" and rows3["elbow"]["recommended"]["id"] == "big"
    # shoulder at 3x needs 8.83 N·m rated: only big (10) passes
    assert rows3["shoulder"]["recommended"]["id"] == "big"


def test_peak_basis_and_unverified_filter():
    # needs 20 x 1.5 = 30 N·m peak: big (30, 0.5 kg) and huge (300, 0.4 kg) pass; huge is lighter
    assert sizing.suggest(CATALOG, 20.0, 1.5, "peak") == "huge_unverified"
    assert sizing.suggest(CATALOG, 20.0, 1.5, "peak", verified_only=True) == "big"
    assert sizing.suggest(CATALOG, 21.0, 1.5, "peak", verified_only=True) is None
    # rated basis falls back to peak for an actuator without a rated torque
    assert sizing.capacity(CATALOG["huge_unverified"], "rated") == (300.0, "peak")


def test_stance_reroots_load_side():
    """A leg standing on its foot: the ankle carries the pelvis, not the foot."""
    s = spec(
        [part("pelvis", 10000), part("shin", 0), part("foot_left", 500)],
        [joint("knee", "pelvis", "shin", (0, 0, 400), actuator="big"),
         joint("ankle", "shin", "foot_left", (0, 0, 50), actuator="big")],
        morphology="biped")
    ov = {"parts": {"pelvis": {"com_mm": [50, 0, 800]}, "foot_left": {"com_mm": [80, 0, 0]}}}
    m = sizing.build_model(s, CATALOG, ov)
    hanging = sizing.joint_loads(m, {}, base="pelvis")
    standing = sizing.joint_loads(m, {}, base="foot_left")
    # hanging from the pelvis, the ankle holds the foot: 0.5 * 9.81 * 0.08
    assert abs(hanging["ankle"]["torque_nm"]) == pytest.approx(0.5 * G * 0.08)
    # standing on the foot, the ankle holds the pelvis: 10 * 9.81 * 0.05
    assert abs(standing["ankle"]["torque_nm"]) == pytest.approx(10 * G * 0.05)
    # legged default stance is the feet; payload goes on the root
    assert sizing.default_stances(m) == ["foot_left"]


def test_trajectory_adds_inertia():
    """Yaw joint (vertical axis, no gravity torque) accelerating at a constant 2 rad/s^2."""
    s, ov = pendulum(axis=(0, 0, 1))
    m = sizing.build_model(s, CATALOG, ov)
    a, dt = 2.0, 0.01
    frames = [{"pitch": math.degrees(0.5 * a * (k * dt) ** 2)} for k in range(21)]
    r = sizing.size(m, CATALOG, trajectory={"dt_s": dt, "frames": frames}, opts=sizing.Options(sweep=False))
    # tau = m r^2 alpha = 1 * 0.01 * 2
    assert r["joints"][0]["required_torque_nm"] == pytest.approx(0.02, rel=1e-6)


def test_relative_origins_match_world():
    s = two_link()
    rel = copy.deepcopy(s)
    rel["joints"][1]["origin_mm"] = [200, 0, 0]  # from shoulder (0)
    rel["joints"][2]["origin_mm"] = [100, 0, 0]  # from elbow (200)
    ov = {"parts": {"hand": {"mass_kg": 0.0}}}
    a = sizing.joint_loads(sizing.build_model(s, CATALOG, ov), {"shoulder": 0.3, "elbow": -0.7})
    b = sizing.joint_loads(sizing.build_model(rel, CATALOG, ov, origins="relative"), {"shoulder": 0.3, "elbow": -0.7})
    for k in a:
        assert a[k]["torque_nm"] == pytest.approx(b[k]["torque_nm"])


def test_bound_is_never_exceeded_on_arm_example():
    sp = json.loads((ROOT / "spec/examples/arm.robot.json").read_text())
    cat = sizing.load_catalog(ROOT / "actuators/catalog.json")
    m = sizing.build_model(sp, cat)
    r = sizing.size(m, cat)
    for row in r["joints"]:
        if row["bound_nm"] is not None:
            assert row["required_torque_nm"] <= row["bound_nm"] + 1e-9


def test_cli_writes_copy_and_leaves_spec_alone(tmp_path):
    import size
    src = ROOT / "spec/examples/arm.robot.json"
    before = src.read_bytes()
    assert size.main([str(src), "--out", str(tmp_path), "--steps", "3"]) == 0
    assert src.read_bytes() == before
    sized = json.loads((tmp_path / "arm.sized.robot.json").read_text())
    report = json.loads((tmp_path / "arm.sizing.json").read_text())
    req = {r["joint"]: r["required_torque_nm"] for r in report["joints"] if r["required_torque_nm"] is not None}
    for j in sized["joints"]:
        if j["name"] in req:
            assert j["required_torque_nm"] == pytest.approx(req[j["name"]], abs=1e-3)
    with pytest.raises(SystemExit):
        size.main([str(src), "--out", str(ROOT / "spec" / "x")])


def test_mujoco_matches_static_for_pendulum(tmp_path):
    mujoco = pytest.importorskip("mujoco")  # noqa: F841  (run with --with mujoco)
    import size
    xml = tmp_path / "p.xml"
    xml.write_text("""<mujoco><option gravity="0 0 -9.81"/><worldbody>
      <body name="link"><joint name="pitch" type="hinge" axis="0 1 0"/>
        <inertial pos="0.1 0 0" mass="1" diaginertia="1e-6 1e-6 1e-6"/></body>
    </worldbody></mujoco>""")
    s, ov = pendulum()
    m = sizing.build_model(s, CATALOG, ov)
    t = size.mujoco_torques(m, xml, [{"q_deg": {"pitch": 60}}], None)
    assert t["pitch"] == pytest.approx(0.981, rel=1e-4)


# ---------------------------------------------------------------- stance balance


def test_tf_inverse_round_trip():
    T = sizing.rot_about(sizing.unit((1, 2, 3)), 0.7, (0.1, -0.2, 0.3)).then(sizing.Tf(sizing.I3, (1.0, 2.0, 3.0)))
    p = (0.4, 0.5, -0.6)
    assert T.inverse().apply(T.apply(p)) == pytest.approx(p)


def stilt():
    """Pelvis 10 kg, 1 m above an ankle pitch joint; foot 200 mm long centred under the ankle."""
    s = spec([part("pelvis", 10000), part("foot_left", 0)],
             [joint("ankle", "pelvis", "foot_left", (0, 0, 0), limits=(-30, 30), actuator="big")],
             morphology="biped")
    ov = {"parts": {"pelvis": {"com_mm": [0, 0, 1000]}},
          "feet": {"foot_left": {"size_mm": [200, 100], "center_mm": [0, 0]}}}
    return s, ov


def test_stance_foot_stays_flat_and_body_tilts():
    s, ov = stilt()
    m = sizing.build_model(s, CATALOG, ov)
    # +10 deg at the ankle with the foot held flat tilts the pelvis by -10 deg about +Y:
    # its CoM moves to x = -sin(10 deg) m, so the ankle holds 10 * 9.81 * sin(10 deg)
    tf = sizing.placed(m, {"ankle": math.radians(10)}, "foot_left")
    assert tf["foot_left"].apply((0.05, 0, 0)) == pytest.approx((0.05, 0, 0))
    c = sizing.centre_of_mass(m, tf)
    assert c[0] == pytest.approx(-math.sin(math.radians(10)))
    t = sizing.joint_loads(m, {"ankle": math.radians(10)}, "foot_left")["ankle"]["torque_nm"]
    assert abs(t) == pytest.approx(10 * G * math.sin(math.radians(10)))


def test_balance_filter_caps_ankle_torque_at_sole_edge():
    s, ov = stilt()
    m = sizing.build_model(s, CATALOG, ov)
    # sweep +-30 deg: only |sin q| <= 0.1 keeps the CoM over the 100 mm half-sole
    r = sizing.size(m, CATALOG, opts=sizing.Options(steps=601, overrides=ov))
    row = r["joints"][0]
    q_edge = math.asin(0.1)  # 5.74 deg
    assert row["required_torque_nm"] <= 10 * G * 0.1 + 1e-9
    assert row["required_torque_nm"] == pytest.approx(10 * G * 0.1, rel=0.02)
    assert abs(row["envelope"]["q_deg"]["ankle"]) <= math.degrees(q_edge) + 1e-9
    # without the filter the 30 deg pose counts: 10 * 9.81 * sin 30
    r2 = sizing.size(m, CATALOG, opts=sizing.Options(steps=601, overrides=ov, balance=False))
    assert r2["joints"][0]["required_torque_nm"] == pytest.approx(10 * G * 0.5)


def test_default_footprint_from_height_warns():
    s, ov = stilt()
    del ov["feet"]
    s["requirements"]["height_mm"] = 800  # foot 200 x 100 mm
    m = sizing.build_model(s, CATALOG, ov)
    assert sizing.footprint(m, "foot_left") == pytest.approx((0, 0, 0.1, 0.05))
    assert any("no footprint" in w for w in m.warnings)


# ---------------------------------------------------------------- contact poses


def legs():
    """Pelvis 10 kg on two 3-segment legs with hip/ankle roll+pitch (as the biped)."""
    parts = [part("pelvis", 10000)]
    joints = []
    for side, y in (("left", 100), ("right", -100)):
        parts += [part(f"hr_{side}", 0), part(f"thigh_{side}", 2000), part(f"shank_{side}", 1000),
                  part(f"ap_{side}", 0), part(f"foot_{side}", 500)]
        joints += [joint(f"hip_roll_{side}", "pelvis", f"hr_{side}", (0, y, 600), (1, 0, 0), limits=(-45, 45)),
                   joint(f"hip_pitch_{side}", f"hr_{side}", f"thigh_{side}", (0, y, 550), limits=(-110, 30)),
                   joint(f"knee_{side}", f"thigh_{side}", f"shank_{side}", (0, y, 300), limits=(0, 135)),
                   joint(f"ankle_pitch_{side}", f"shank_{side}", f"ap_{side}", (0, y, 50), limits=(-40, 40)),
                   joint(f"ankle_roll_{side}", f"ap_{side}", f"foot_{side}", (0, y, 40), (1, 0, 0), limits=(-30, 30))]
    s = spec(parts, joints, morphology="biped")
    ov = {"parts": {"pelvis": {"com_mm": [0, 0, 650]}},
          "feet": {f"foot_{sd}": {"size_mm": [200, 100], "center_mm": [20, y]} for sd, y in (("left", 100), ("right", -100))}}
    return s, ov


def soles_of(m, ov):
    return {f: sizing.footprint(m, f, ov) for f in ("foot_left", "foot_right")}


def test_double_support_standing_splits_weight():
    s, ov = legs()
    m = sizing.build_model(s, CATALOG, ov)
    loads, diag = sizing.contact_loads(m, {}, ["foot_left", "foot_right"], soles_of(m, ov))
    W = (10 + 2 * 3.5) * G
    assert diag["forces_n"]["foot_left"] == pytest.approx(W / 2, abs=0.01)
    # symmetric, CoM over the ankle line in x and between the feet: GRF straight up under each
    # ankle (CoP x = CoM x = 0) and all masses on the vertical through the joints -> no torque
    for k, v in loads.items():
        assert v["torque_nm"] == pytest.approx(0.0, abs=1e-9), k


def test_double_support_knee_hand_computed():
    """Half squat (knee 60 deg): knee torque equals the moment of the foot-side forces."""
    s, ov = legs()
    m = sizing.build_model(s, CATALOG, ov)
    q = sizing.deg_pose(m, {f"{j}_{sd}": v for sd in ("left", "right")
                            for j, v in (("hip_pitch", -30), ("knee", 60), ("ankle_pitch", -30))})
    loads, diag = sizing.contact_loads(m, q, ["foot_left", "foot_right"], soles_of(m, ov))
    tf = sizing.forward(m, q)
    com = sizing.centre_of_mass(m, tf)
    knee = tf["thigh_left"].apply(m.joints["knee_left"].origin)
    W = (10 + 2 * 3.5) * G
    # foot side of the left knee: GRF W/2 at x = com_x, minus shank (1 kg) and foot (0.5 kg)
    below = [x for x in m.masses if x.label in ("shank_left", "foot_left")]
    expected = (com[0] - knee[0]) * (W / 2) - sum((tf[x.label].apply(x.com)[0] - knee[0]) * x.kg * G for x in below)
    # torque about +Y from a vertical force F at horizontal offset dx is -dx * F
    assert loads["knee_left"]["torque_nm"] == pytest.approx(-expected, rel=1e-9)
    assert diag["cop_inside"] and diag["sole_height_spread_mm"] == pytest.approx(0.0, abs=1e-6)


def test_single_support_matches_stance_formula_and_balances():
    s, ov = legs()
    m = sizing.build_model(s, CATALOG, ov)
    sol = soles_of(m, ov)
    q0 = sizing.deg_pose(m, {"hip_pitch_right": -20, "knee_right": 40, "ankle_pitch_right": -20})
    q, resid = sizing.auto_balance(m, q0, "foot_left", sol["foot_left"])
    assert resid < 1e-6
    tf = sizing.forward(m, q)
    assert sizing.foot_tilt_deg(tf, "foot_left") == pytest.approx(0.0, abs=1e-6)  # pelvis upright, foot flat
    a, diag = sizing.contact_loads(m, q, ["foot_left"], sol)
    b = sizing.joint_loads(m, q, "foot_left")
    for k in a:
        assert abs(a[k]["torque_nm"]) == pytest.approx(abs(b[k]["torque_nm"]), abs=1e-9), k
    assert diag["cop_inside"]


def test_pose_set_rejects_unbalanced_and_uneven():
    s, ov = legs()
    m = sizing.build_model(s, CATALOG, ov)
    sol = soles_of(m, ov)
    res = sizing.run_pose_set(m, [
        {"name": "lean_off", "contact": ["foot_left"], "balance": "none", "q_deg": {}},  # CoM between the feet
        {"name": "one_knee", "contact": ["foot_left", "foot_right"], "q_deg": {"knee_left": 30, "hip_pitch_left": -15, "ankle_pitch_left": -15}},
        {"name": "stand", "contact": ["foot_left", "foot_right"], "q_deg": {}},
    ], sol)
    v = {r["name"]: r["valid"] for r in res}
    assert v == {"lean_off": False, "one_knee": False, "stand": True}


def test_report_matches_schema():
    jsonschema = pytest.importorskip("jsonschema")
    schema = json.loads((HERE.parent / "sizing-report.schema.json").read_text())
    s, ov = legs()
    for j in s["joints"]:
        j["actuator"] = "big"
    m = sizing.build_model(s, CATALOG, ov)
    r = sizing.size(m, CATALOG, opts=sizing.Options(steps=3, overrides=ov),
                    pose_set=[{"name": "stand", "contact": ["foot_left", "foot_right"], "q_deg": {}}])
    jsonschema.validate(json.loads(json.dumps(r)), schema)
    sp = json.loads((ROOT / "spec/examples/arm.robot.json").read_text())
    cat = sizing.load_catalog(ROOT / "actuators/catalog.json")
    r = sizing.size(sizing.build_model(sp, cat), cat, opts=sizing.Options(steps=3))
    jsonschema.validate(json.loads(json.dumps(r)), schema)


def test_cop_excursion_ankle_torque_hand_computed():
    """Single support with the CoP moved to the toe: ankle pitch carries W times the lever from the
    ankle to the CoP, corrected by the inverted-pendulum horizontal force at the sole."""
    s, ov = stilt()
    m = sizing.build_model(s, CATALOG, ov)
    sol = {"foot_left": sizing.footprint(m, "foot_left", ov)}
    W = 10 * G
    loads, _ = sizing.contact_loads(m, {}, ["foot_left"], sol, cop_offset=(0.08, 0.0))
    # CoP at x = 0.08, z = 0 (ankle at the origin, sole at z = 0); CoM at (0, 0, 1)
    # F_h = W (0 - 0.08) / 1 ; moment about +Y of F = (Fh, 0, W) at r = (0.08, 0, 0): r_z Fh - r_x W
    expected = 0.0 * (W * -0.08) - 0.08 * W
    assert loads["ankle"]["torque_nm"] == pytest.approx(expected)
    res = sizing.run_pose_set(m, [{"name": "st", "contact": ["foot_left"], "balance": "none", "q_deg": {}}], sol, cop_excursion=0.8)
    names = [r["name"] for r in res]
    assert names == ["st", "st@cop_toe", "st@cop_heel", "st@cop_left_edge", "st@cop_right_edge"]
    assert abs(res[1]["loads"]["ankle"]["torque_nm"]) == pytest.approx(0.8 * 0.1 * W)


# ---------------------------------------------------------------- MuJoCo cross-check


def model_to_mjcf(m, floating=False, com_shift=(0.0, 0.0, 0.0)):
    """MJCF with one body per part, root-parallel frames on the joint origins (as sim/build.py
    writes them); every part's point mass becomes the body's inertial, shifted by com_shift (m)."""
    kg = {x.label: (x.kg, x.com) for x in m.masses if x.what == "part"}

    def origin(label):
        return m.child_joint[label].origin if label in m.child_joint else (0.0, 0.0, 0.0)

    def body(label, parent_origin, indent):
        o = origin(label)
        pos = sizing.sub(o, parent_origin)
        mass, com = kg.get(label, (1e-6, o))
        ip = sizing.add(sizing.sub(com, o), com_shift)
        lines = [f'{indent}<body name="{label}" pos="{pos[0]} {pos[1]} {pos[2]}">']
        if label in m.child_joint and m.child_joint[label].type != "fixed":
            j = m.child_joint[label]
            t = "hinge" if j.type == "revolute" else "slide"
            lines.append(f'{indent}  <joint name="{j.name}" type="{t}" axis="{j.axis[0]} {j.axis[1]} {j.axis[2]}"/>')
        elif label == m.root and floating:
            lines.append(f'{indent}  <freejoint name="root"/>')
        lines.append(f'{indent}  <inertial pos="{ip[0]} {ip[1]} {ip[2]}" mass="{mass}" diaginertia="1e-6 1e-6 1e-6"/>')
        for j in m.children[label]:
            lines += body(j.child, o, indent + "  ")
        lines.append(f"{indent}</body>")
        return lines

    return "<mujoco><option gravity='0 0 -9.81'/><worldbody>\n" + "\n".join(body(m.root, (0.0, 0.0, 0.0), "  ")) + "\n</worldbody></mujoco>"


def test_engine_matches_mujoco_fixed_base(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    import random
    import mujoco_check as mc
    s = two_link()
    m = sizing.build_model(s, CATALOG, {"parts": {"hand": {"mass_kg": 0.0}}, "payload_kg": 0.0})
    xml = tmp_path / "t.xml"
    xml.write_text(model_to_mjcf(m))
    mm_, d = mujoco.MjModel.from_xml_path(str(xml)), None
    d = mujoco.MjData(mm_)
    jids = mc.joint_ids(mm_, ["shoulder", "elbow"])
    rng = random.Random(1)
    for _ in range(50):
        q = {"shoulder": rng.uniform(-3, 3), "elbow": rng.uniform(-3, 3)}
        e = sizing.joint_loads(m, q)
        t = mc.gravity_torques(mm_, d, jids, q)
        for n in q:
            # MuJoCo gives the torque the actuator applies; the engine the load moment (opposite sign)
            assert t[n] == pytest.approx(-e[n]["torque_nm"], abs=1e-5)


def test_engine_matches_mujoco_standing_and_reads_mjcf_inertials(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    import mujoco_check as mc
    s, ov = legs()
    m = sizing.build_model(s, CATALOG, ov)
    xml = tmp_path / "legs.xml"
    xml.write_text(model_to_mjcf(m, floating=True, com_shift=(0.012, -0.004, 0.02)))  # CAD differs from the estimate
    # the engine with its own estimate differs from MuJoCo; with the MJCF inertials it matches
    sizing.use_mjcf_inertials(m, xml, scale_to_estimate=False)
    mm_ = mujoco.MjModel.from_xml_path(str(xml))
    d = mujoco.MjData(mm_)
    jids = mc.joint_ids(mm_, [n for n, j in m.joints.items() if j.type != "fixed"])
    soles = {f: sizing.footprint(m, f, ov) for f in ("foot_left", "foot_right")}
    sl = {f: mc.sole_local(mm_, d, f, soles[f]) for f in soles}
    res = sizing.run_pose_set(m, [
        {"name": "squat", "contact": ["foot_left", "foot_right"],
         "q_deg": {f"{j}_{sd}": v for sd in ("left", "right") for j, v in (("hip_pitch", -30), ("knee", 60), ("ankle_pitch", -30))}},
        {"name": "one_leg", "contact": ["foot_left"], "q_deg": {"hip_pitch_right": -20, "knee_right": 40, "ankle_pitch_right": -20}},
    ], soles, cop_excursion=0.8)
    assert len(res) == 6 and all(r["valid"] for r in res)
    for r in res:
        q = r["q"]
        off = tuple(v / 1000 for v in r["cop_offset_mm"]) if "cop_offset_mm" in r else None
        t, _ = mc.contact_torques(mm_, d, jids, q, r["contact"], sl, off)
        for n, ld in r["loads"].items():
            if "torque_nm" in ld:
                assert t[n] == pytest.approx(-ld["torque_nm"], abs=1e-4), (r["name"], n)


def test_rsu_transmission_sizes_the_motors():
    """A foot on a universal joint (pitch, then roll) driven by an RSU transmission: the joints carry no actuator and
    say so; each motor gets a row whose torque satisfies tau_joint = J^T tau_motor at the worst pose."""
    jsonschema = pytest.importorskip("jsonschema")
    sys.path.insert(0, str(ROOT / "engine" / "ankle"))
    import rsu
    legs_ = [{"name": "a", "a_mm": [0, 50, 200], "b_mm": [70, 50, -10], "psi_deg": -90, "crank_mm": 70,
              "rod_mm": 210, "actuator": "big", "motor_joint": "motor_a"},
             {"name": "b", "a_mm": [0, -50, 100], "b_mm": [70, -50, -10], "psi_deg": -90, "crank_mm": 70,
              "rod_mm": 110, "actuator": "big", "motor_joint": "motor_b"}]
    s = spec([part("shank"), part("cross", 0), part("foot", 2000)],
             [joint("pitch", "shank", "cross", (0, 0, 0), (0, 1, 0), limits=(-40, 40)),
              joint("roll", "cross", "foot", (0, 0, 0), (1, 0, 0), limits=(-25, 25))])
    s["transmissions"] = [{"name": "ankle", "type": "rsu_ankle", "joints": {"roll": "roll", "pitch": "pitch"},
                           "origin_mm": [0, 0, 0], "legs": legs_}]
    ov = {"parts": {"foot": {"com_mm": [60, 20, -30]}}}
    m = sizing.build_model(s, CATALOG, ov)
    r = sizing.size(m, CATALOG, opts=sizing.Options(steps=5, overrides=ov))
    rows = {x["joint"]: x for x in r["joints"]}
    assert rows["pitch"]["status"] == rows["roll"]["status"] == "transmission"
    assert rows["pitch"]["actuator"] is None
    ank = rsu.from_transmission(s["transmissions"][0])
    for name in ("motor_a", "motor_b"):
        row = rows[name]
        assert row["type"] == "transmission_motor" and row["actuator"] == "big"
        env = row["envelope"]
        q = env["q_deg"]
        tj = env["joint_torques_nm"]
        tm = ank.motor_torques(math.radians(q["roll"]), math.radians(q["pitch"]), tj["roll"], tj["pitch"])
        assert max(abs(v) for v in tm) >= row["required_torque_nm"] - 1e-3
        assert row["required_torque_nm"] == pytest.approx(abs(tm[0 if name == "motor_a" else 1]), abs=1e-3)
        assert row["margin"] == pytest.approx(10.0 / row["required_torque_nm"], rel=1e-3)
    # zero pose: tau_joint is the foot's gravity moment; the motors' torques are J^-T of it
    zero = sizing.joint_loads(m, {})
    tm0 = ank.motor_torques(0, 0, zero["roll"]["torque_nm"], zero["pitch"]["torque_nm"])
    assert abs(zero["pitch"]["torque_nm"]) == pytest.approx(2 * G * 0.06, rel=1e-6)
    assert ank.joint_torques(0, 0, tm0) == pytest.approx((zero["roll"]["torque_nm"], zero["pitch"]["torque_nm"]))
    schema = json.loads((HERE.parent / "sizing-report.schema.json").read_text())
    jsonschema.validate(json.loads(json.dumps(r)), schema)
