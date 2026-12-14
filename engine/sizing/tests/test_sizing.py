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
    assert rows["elbow"]["status"] == "pass" and rows["elbow"]["suggestion"] == "small"
    # with a 3x target the elbow fails (2.04 < 3) and big becomes the suggestion
    s3 = copy.deepcopy(s)
    s3["requirements"]["torque_margin_target"] = 3.0
    m3 = sizing.build_model(s3, CATALOG, {"parts": {"hand": {"mass_kg": 0.0}}})
    rows3 = {x["joint"]: x for x in sizing.size(m3, CATALOG, opts=vo)["joints"]}
    assert rows3["elbow"]["status"] == "fail" and rows3["elbow"]["suggestion"] == "big"
    # shoulder at 3x needs 8.83 N·m rated: only big (10) passes
    assert rows3["shoulder"]["suggestion"] == "big"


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
        if "bound_nm" in row:
            assert row["required_torque_nm"] <= row["bound_nm"] + 1e-9


def test_cli_writes_copy_and_leaves_spec_alone(tmp_path):
    import size
    src = ROOT / "spec/examples/arm.robot.json"
    before = src.read_bytes()
    assert size.main([str(src), "--out", str(tmp_path), "--steps", "3"]) == 0
    assert src.read_bytes() == before
    sized = json.loads((tmp_path / "arm.sized.robot.json").read_text())
    report = json.loads((tmp_path / "arm.sizing.json").read_text())
    req = {r["joint"]: r["required_torque_nm"] for r in report["joints"] if "required_torque_nm" in r}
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
    assert abs(row["worst_q_deg"]["ankle"]) <= math.degrees(q_edge) + 1e-9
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
