"""RSU parallel ankle: kinematics, Jacobian and torque mapping (pure Python, no dependencies).

After Cervettini, Mauceri et al., "A Framework for Optimal Ankle Design of Humanoid Robots" (Humanoids 2025,
arXiv:2509.16469), Sec. III-B/C. The foot hangs from the shank on a passive universal joint U0 (pitch about the
shank's Y, then roll about the foot's X: W_R_F = Ry(pitch) Rx(roll)). Two legs close the loop; each is
Revolute (motor on the shank) - Spherical (crank tip) - Universal (rod end on the foot):

    a   crank pivot R_i on the motor axis, shank frame, relative to U0 (mm)
    b   rod end U_i on the foot, foot frame, relative to U0 (mm)
    psi motor axis = Rz(psi) x_hat (deg); the crank is Rz(psi) Rx(alpha) [0, crank, 0]
    crank, rod   lengths (mm)

The joint angles are the spec's `ankle_roll` (phi) and `ankle_pitch` (theta), in radians here. Motor angles alpha
are measured as above; `alpha0` (the IK at the neutral pose) is the zero a motor encoder would use.

Velocities: alpha_dot = J q_dot with q = (roll, pitch), J = d alpha / d q (2 x 2).
Torques (virtual work): tau_joint = J^T tau_motor, so tau_motor = J^-T tau_joint.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

Vec = tuple[float, float, float]


def _rx(a, v):
    c, s = math.cos(a), math.sin(a)
    return (v[0], c * v[1] - s * v[2], s * v[1] + c * v[2])


def _ry(a, v):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2])


def _rz(a, v):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])


def _sub(p, q):
    return (p[0] - q[0], p[1] - q[1], p[2] - q[2])


def _dot(p, q):
    return p[0] * q[0] + p[1] * q[1] + p[2] * q[2]


def _norm(p):
    return math.sqrt(_dot(p, p))


def foot_rotation(roll, pitch, v):
    """W_R_F v = Ry(pitch) Rx(roll) v."""
    return _ry(pitch, _rx(roll, v))


@dataclass
class Leg:
    a: Vec
    b: Vec
    psi_deg: float
    crank: float
    rod: float
    branch: int = 0          # +1 / -1: which of the two IK solutions; 0 = pick the one at alpha = 0 at neutral

    def __post_init__(self):
        if self.branch == 0:
            self.branch = 1
            a_plus = self._alpha(0.0, 0.0)
            self.branch = -1
            a_minus = self._alpha(0.0, 0.0)
            self.branch = 1 if abs(_wrap(a_plus)) <= abs(_wrap(a_minus)) else -1

    def _frame(self):
        psi = math.radians(self.psi_deg)
        e1 = _rz(psi, (0.0, 1.0, 0.0))   # crank direction at alpha = 0
        e2 = _rz(psi, (0.0, 0.0, 1.0))   # crank direction at alpha = 90 deg
        return e1, e2

    def closure(self, roll, pitch):
        """(k, rho, phase): the loop closes iff |k / rho| <= 1 (paper eq. 8-9)."""
        u = foot_rotation(roll, pitch, self.b)
        d = _sub(self.a, u)                       # U_i -> R_i
        e1, e2 = self._frame()
        # |d + c(alpha)|^2 = r^2 -> A cos(alpha) + B sin(alpha) = k
        A, B = self.crank * _dot(d, e1), self.crank * _dot(d, e2)
        k = (self.rod ** 2 - self.crank ** 2 - _dot(d, d)) / 2.0
        return k, math.hypot(A, B), math.atan2(B, A)

    def _alpha(self, roll, pitch):
        k, rho, phase = self.closure(roll, pitch)
        if rho < 1e-12 or abs(k) > rho:
            raise ValueError(f"RSU leg cannot close at roll {math.degrees(roll):.1f}, pitch {math.degrees(pitch):.1f} deg "
                             f"(|k/rho| = {abs(k) / max(rho, 1e-12):.3f})")
        return phase + self.branch * math.acos(k / rho)

    def alpha(self, roll, pitch):
        return _wrap(self._alpha(roll, pitch))

    def crank_tip(self, alpha):
        e1, e2 = self._frame()
        return tuple(self.a[i] + self.crank * (math.cos(alpha) * e1[i] + math.sin(alpha) * e2[i]) for i in range(3))

    def rod_end(self, roll, pitch):
        return foot_rotation(roll, pitch, self.b)

    def transmission_angle(self, roll, pitch):
        """Angle between crank and rod at the spherical joint, deg (90 = best force transfer, 0/180 = singular)."""
        al = self.alpha(roll, pitch)
        s = self.crank_tip(al)
        c = _sub(s, self.a)
        r = _sub(self.rod_end(roll, pitch), s)
        return math.degrees(math.acos(max(-1.0, min(1.0, _dot(c, r) / (_norm(c) * _norm(r))))))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Ankle:
    """Two RSU legs. Angles in radians; torques in N m (signed, about the spec's joint axes)."""

    def __init__(self, legs: list[Leg]):
        if len(legs) != 2:
            raise ValueError("an RSU ankle has two legs")
        self.legs = legs

    def ik(self, roll, pitch):
        return [lg.alpha(roll, pitch) for lg in self.legs]

    def jacobian(self, roll, pitch, h=1e-6):
        """J[i][j] = d alpha_i / d q_j, q = (roll, pitch)."""
        J = [[0.0, 0.0], [0.0, 0.0]]
        for j in range(2):
            dq = (h, 0.0) if j == 0 else (0.0, h)
            ap = self.ik(roll + dq[0], pitch + dq[1])
            am = self.ik(roll - dq[0], pitch - dq[1])
            for i in range(2):
                J[i][j] = _wrap(ap[i] - am[i]) / (2 * h)
        return J

    def motor_torques(self, roll, pitch, tau_roll, tau_pitch):
        """tau_motor = J^-T tau_joint."""
        J = self.jacobian(roll, pitch)
        # J^T = [[J00, J10], [J01, J11]]; solve J^T x = tau
        a, b, c, d = J[0][0], J[1][0], J[0][1], J[1][1]
        det = a * d - b * c
        if abs(det) < 1e-12:
            raise ValueError(f"singular ankle at roll {math.degrees(roll):.1f}, pitch {math.degrees(pitch):.1f} deg")
        return [(d * tau_roll - b * tau_pitch) / det, (-c * tau_roll + a * tau_pitch) / det]

    def joint_torques(self, roll, pitch, tau_motor):
        """tau_joint = J^T tau_motor -> (roll, pitch)."""
        J = self.jacobian(roll, pitch)
        return (J[0][0] * tau_motor[0] + J[1][0] * tau_motor[1], J[0][1] * tau_motor[0] + J[1][1] * tau_motor[1])

    def axis_capacity(self, roll, pitch, motor_nm):
        """Largest pure roll and pure pitch torque (N m) the ankle holds here with |tau_motor_i| <= motor_nm[i]."""
        out = []
        for unit in ((1.0, 0.0), (0.0, 1.0)):
            t = self.motor_torques(roll, pitch, *unit)
            out.append(min(motor_nm[i] / abs(t[i]) if abs(t[i]) > 1e-12 else math.inf for i in range(2)))
        return tuple(out)

    def manipulability_ratio(self, roll, pitch):
        """kappa = sqrt(lambda_max / lambda_min) of J J^T (paper eq. 1)."""
        J = self.jacobian(roll, pitch)
        m00 = J[0][0] ** 2 + J[0][1] ** 2
        m11 = J[1][0] ** 2 + J[1][1] ** 2
        m01 = J[0][0] * J[1][0] + J[0][1] * J[1][1]
        tr, det = m00 + m11, m00 * m11 - m01 ** 2
        disc = math.sqrt(max(tr * tr / 4 - det, 0.0))
        lo, hi = tr / 2 - disc, tr / 2 + disc
        return math.sqrt(hi / lo) if lo > 1e-15 else math.inf

    def grid(self, roll_deg, pitch_deg, step_deg=2.5):
        """(roll, pitch) in radians over a rectangle of joint angles in degrees, edges included."""
        def rng(lo, hi):
            n = max(1, int(round((hi - lo) / step_deg)))
            return [math.radians(lo + (hi - lo) * k / n) for k in range(n + 1)]
        return [(r, p) for r in rng(*roll_deg) for p in rng(*pitch_deg)]

    def workspace_report(self, roll_deg, pitch_deg, motor_nm, step_deg=2.5):
        """Check the loop closes over the region and summarise transmission there."""
        worst_k, min_tx, max_tx, worst_kappa = 0.0, 180.0, 0.0, 1.0
        cap_roll, cap_pitch = math.inf, math.inf
        open_at = []
        for r, p in self.grid(roll_deg, pitch_deg, step_deg):
            ks = [abs(k) / rho for k, rho, _ in (lg.closure(r, p) for lg in self.legs)]
            worst_k = max(worst_k, *ks)
            if max(ks) >= 1.0:
                open_at.append((round(math.degrees(r), 1), round(math.degrees(p), 1)))
                continue
            for lg in self.legs:
                tx = lg.transmission_angle(r, p)
                min_tx, max_tx = min(min_tx, tx), max(max_tx, tx)
            worst_kappa = max(worst_kappa, self.manipulability_ratio(r, p))
            cr, cp = self.axis_capacity(r, p, motor_nm)
            cap_roll, cap_pitch = min(cap_roll, cr), min(cap_pitch, cp)
        return {"closes": not open_at, "open_at_deg": open_at[:10], "max_k_over_rho": round(worst_k, 4),
                "transmission_angle_deg": [round(min_tx, 1), round(max_tx, 1)],
                "max_manipulability_ratio": round(worst_kappa, 3),
                "min_roll_capacity_nm": round(cap_roll, 3), "min_pitch_capacity_nm": round(cap_pitch, 3)}


def crank_rod_bounds(leg: Leg, region):
    """The paper's reparameterisation bounds (Sec. III-C) for this leg's a, b, psi over `region` [(roll, pitch)]:
    c_min, and [r_min, r_max] for the leg's own crank length. Any crank >= c_min with a rod inside the interval
    closes the loop everywhere in the region."""
    e1, e2 = leg._frame()
    dn = []
    for r, p in region:
        d = _sub(leg.a, foot_rotation(r, p, leg.b))
        n = _norm(d)
        dh = (d[0] / n, d[1] / n, d[2] / n)
        rho = math.hypot(_dot(dh, e1), _dot(dh, e2))
        dn.append((n, rho))
    dmin, dmax = min(n for n, _ in dn), max(n for n, _ in dn)
    c_min = max(abs(dmax * dmin - n * n) / (2 * n * rho) for n, rho in dn)
    c = leg.crank
    r2_lo = max(c * c + n * n - 2 * c * n * rho for n, rho in dn)
    r2_hi = min(c * c + n * n + 2 * c * n * rho for n, rho in dn)
    return {"c_min": c_min, "r_min": math.sqrt(max(r2_lo, 0.0)), "r_max": math.sqrt(max(r2_hi, 0.0)) if r2_hi > 0 else 0.0}


def from_transmission(t: dict) -> Ankle:
    """An Ankle from a spec `transmissions[]` entry of type 'rsu_ankle'."""
    return Ankle([Leg(tuple(l["a_mm"]), tuple(l["b_mm"]), l["psi_deg"], l["crank_mm"], l["rod_mm"], l.get("branch", 0))
                  for l in t["legs"]])
