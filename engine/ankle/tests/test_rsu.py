"""Checks for the RSU parallel-ankle kinematics.

    uv run --with pytest pytest engine/ankle/tests
"""
import math
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import rsu  # noqa: E402

# The prototype's left ankle (cad/templates/biped.py, ankle="parallel", X8-120 motors, X10-200 knee).
H_A, H_B, Y, C = 205.0, 101.0, 54.75, 70.0
PROTO = [rsu.Leg((0, Y, H_A), (C, Y, -10), -90, C, H_A + 10), rsu.Leg((0, -Y, H_B), (C, -Y, -10), -90, C, H_B + 10)]
ROLL, PITCH = (-25, 25), (-40, 40)

# Fig. 4 of the paper (arXiv:2509.16469): gamma = delta = 0.001 puts crank and rod at their bounds.
PAPER_A = [(-86, 40, 235), (-86, -40, 235)]
PAPER_B = [(-34, 36, 36), (-34, -36, 36)]


def _dist(p, q):
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(p, q)))


def test_neutral_crank_is_horizontal_and_loop_closes():
    ank = rsu.Ankle(PROTO)
    assert ank.ik(0, 0) == pytest.approx([0.0, 0.0], abs=1e-9)
    for lg in PROTO:
        assert lg.crank_tip(0.0) == pytest.approx((C, lg.a[1], lg.a[2]))


@pytest.mark.parametrize("roll,pitch", [(0, 0), (25, 40), (-25, 40), (25, -40), (-25, -40), (10, -30), (-17, 22)])
def test_loop_closure_residual(roll, pitch):
    """|S_i - U_i| = rod at the IK solution: the rod really reaches the foot."""
    r, p = math.radians(roll), math.radians(pitch)
    ank = rsu.Ankle(PROTO)
    for lg, al in zip(ank.legs, ank.ik(r, p)):
        assert _dist(lg.crank_tip(al), lg.rod_end(r, p)) == pytest.approx(lg.rod, abs=1e-9)


def test_jacobian_matches_hand_value_at_neutral():
    """At neutral the crank is perpendicular to a vertical rod, so pitch maps 1:1 (lever C over C) and roll maps
    by Y / C, with opposite signs on the two sides."""
    J = rsu.Ankle(PROTO).jacobian(0, 0)
    assert J[0][1] == pytest.approx(-1.0, rel=1e-6)          # pitch: both cranks turn with the foot
    assert J[1][1] == pytest.approx(-1.0, rel=1e-6)
    assert J[0][0] == pytest.approx(Y / C, rel=1e-6)          # roll: lever Y at the foot, C at the crank
    assert J[1][0] == pytest.approx(-Y / C, rel=1e-6)


def test_virtual_work_round_trip():
    ank = rsu.Ankle(PROTO)
    r, p = math.radians(12), math.radians(-25)
    tm = ank.motor_torques(r, p, 17.0, -38.0)
    assert ank.joint_torques(r, p, tm) == pytest.approx((17.0, -38.0), rel=1e-9)
    # power balance: tau_joint . q_dot = tau_motor . alpha_dot
    J = ank.jacobian(r, p)
    qd = (0.3, -0.7)
    ad = [J[i][0] * qd[0] + J[i][1] * qd[1] for i in range(2)]
    assert 17.0 * qd[0] - 38.0 * qd[1] == pytest.approx(tm[0] * ad[0] + tm[1] * ad[1], rel=1e-6)


def test_pure_pitch_is_shared_equally_at_neutral():
    tm = rsu.Ankle(PROTO).motor_torques(0, 0, 0.0, 40.0)
    assert abs(tm[0]) == pytest.approx(20.0, rel=1e-6)
    assert abs(tm[1]) == pytest.approx(20.0, rel=1e-6)


def test_prototype_workspace_closes_with_margin():
    w = rsu.Ankle(PROTO).workspace_report(ROLL, PITCH, (43, 43), step_deg=2.5)
    assert w["closes"]
    assert w["max_k_over_rho"] < 0.95
    lo, hi = w["transmission_angle_deg"]
    assert lo > 30 and hi < 155
    # two X8-120 (43 N m rated) hold more than the serial X10-200 / X8-120 pair (60 / 43 N m) everywhere
    assert w["min_pitch_capacity_nm"] > 60
    assert w["min_roll_capacity_nm"] > 43


def test_open_loop_is_reported_not_hidden():
    short = [rsu.Leg((0, Y, H_A), (C, Y, -10), -90, 30, H_A + 10), PROTO[1]]
    w = rsu.Ankle(short).workspace_report(ROLL, PITCH, (43, 43), step_deg=5)
    assert not w["closes"] and w["open_at_deg"]
    with pytest.raises(ValueError):
        rsu.Ankle(short).ik(math.radians(25), math.radians(-40))


@pytest.mark.parametrize("half", [15, 45, 90])
def test_paper_reparameterisation_keeps_region_feasible(half):
    """Sec. III-C: crank = c_min / (1 - gamma), rod = (1 - delta) r_min + delta r_max closes the loop over the region
    (the paper's Fig. 4 test, with its parameters)."""
    region_deg = ((-half, half), (-half, half))
    legs = []
    for a, b, psi in zip(PAPER_A, PAPER_B, (-90, 90)):
        probe = rsu.Leg(a, b, psi, 100.0, 100.0, branch=1)
        reg = rsu.Ankle([probe, probe]).grid(*region_deg, step_deg=5)
        c = rsu.crank_rod_bounds(probe, reg)["c_min"] / (1 - 0.3)
        probe.crank = c
        bnd = rsu.crank_rod_bounds(probe, reg)
        assert bnd["r_min"] <= bnd["r_max"]
        legs.append(rsu.Leg(a, b, psi, c, 0.5 * (bnd["r_min"] + bnd["r_max"]), branch=1))
    for lg in legs:
        for r, p in rsu.Ankle(legs).grid(*region_deg, step_deg=5):
            k, rho, _ = lg.closure(r, p)
            assert abs(k) <= rho * (1 + 1e-9)


def test_from_transmission_matches_spec_record():
    t = {"legs": [{"a_mm": list(PROTO[0].a), "b_mm": list(PROTO[0].b), "psi_deg": -90, "crank_mm": C,
                   "rod_mm": PROTO[0].rod, "actuator": "x"},
                  {"a_mm": list(PROTO[1].a), "b_mm": list(PROTO[1].b), "psi_deg": -90, "crank_mm": C,
                   "rod_mm": PROTO[1].rod, "actuator": "x"}]}
    ank = rsu.from_transmission(t)
    r, p = math.radians(-8), math.radians(31)
    assert ank.ik(r, p) == pytest.approx(rsu.Ankle(PROTO).ik(r, p))
