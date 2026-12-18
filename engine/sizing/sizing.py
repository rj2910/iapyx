"""Actuator sizing for Daedalus robot specs (pure Python, no dependencies).

Static model: every part is a point mass at an estimated centre of mass. For each pose the
torque a revolute joint must hold is the gravity moment, about its axis, of everything on the
load side of that joint (payload included). A trajectory adds a point-mass inertia term.

Conventions (see docs/architecture.md): spec units are mm / deg / kg; internally SI (m, rad).
Gravity is -Z. Joint `origin_mm` and `axis` are read as positions/directions in the robot frame
at the spec's zero pose (what spec/examples/arm.robot.json does); `origins="relative"` reads
each origin as an offset from the parent part's own joint origin instead.
"""
from __future__ import annotations

import itertools
import json
import math
import random
from dataclasses import dataclass, field
from pathlib import Path
import sys as _sys

_ANKLE_LIB = Path(__file__).resolve().parents[1] / "ankle"
if str(_ANKLE_LIB) not in _sys.path:
    _sys.path.insert(0, str(_ANKLE_LIB))
import rsu  # noqa: E402  (parallel-ankle kinematics, pure Python)

G = 9.81  # m/s^2

# ---------------------------------------------------------------- small vector maths

Vec = tuple[float, float, float]
Mat = tuple[Vec, Vec, Vec]
I3: Mat = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a: Vec, s: float) -> Vec:
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a: Vec) -> float:
    return math.sqrt(dot(a, a))


def unit(a: Vec) -> Vec:
    n = norm(a)
    if n == 0:
        raise ValueError("zero-length joint axis")
    return scale(a, 1.0 / n)


def matvec(m: Mat, v: Vec) -> Vec:
    return (dot(m[0], v), dot(m[1], v), dot(m[2], v))


def matmul(a: Mat, b: Mat) -> Mat:
    cols = list(zip(*b))
    return tuple(tuple(dot(r, c) for c in cols) for r in a)  # type: ignore[return-value]


def rot(axis: Vec, angle: float) -> Mat:
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1 - c
    return (
        (c + x * x * C, x * y * C - z * s, x * z * C + y * s),
        (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
        (z * x * C - y * s, z * y * C + x * s, c + z * z * C),
    )


@dataclass(frozen=True)
class Tf:
    """Rigid transform p -> R p + t."""

    R: Mat = I3
    t: Vec = (0.0, 0.0, 0.0)

    def apply(self, p: Vec) -> Vec:
        return add(matvec(self.R, p), self.t)

    def then(self, other: "Tf") -> "Tf":
        """self ∘ other: apply `other` first, then self."""
        return Tf(matmul(self.R, other.R), add(matvec(self.R, other.t), self.t))

    def inverse(self) -> "Tf":
        Rt: Mat = tuple(zip(*self.R))  # type: ignore[assignment]
        return Tf(Rt, scale(matvec(Rt, self.t), -1.0))


def rot_about(axis: Vec, angle: float, pivot: Vec) -> Tf:
    R = rot(axis, angle)
    return Tf(R, sub(pivot, matvec(R, pivot)))


# ---------------------------------------------------------------- model


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    axis: Vec  # unit, robot frame, zero pose
    origin: Vec  # m, robot frame, zero pose
    limits: tuple[float, float] | None  # rad (revolute) or m (prismatic)
    actuator: str | None
    raw: dict


@dataclass
class Mass:
    label: str  # part the mass is attached to
    kg: float
    com: Vec  # m, robot frame, zero pose
    what: str  # "part", "payload"


@dataclass
class Model:
    spec: dict
    root: str
    joints: dict[str, Joint]
    child_joint: dict[str, Joint]  # part label -> joint whose child it is
    children: dict[str, list[Joint]]  # part label -> joints whose parent it is
    masses: list[Mass]
    warnings: list[str] = field(default_factory=list)
    mass_info: dict = field(default_factory=dict)

    def ancestors_joints(self, label: str) -> list[Joint]:
        """Joints from the root down to `label` (root first)."""
        out = []
        while label in self.child_joint:
            j = self.child_joint[label]
            out.append(j)
            label = j.parent
        return out[::-1]

    def subtree(self, label: str) -> set[str]:
        out, stack = set(), [label]
        while stack:
            p = stack.pop()
            out.add(p)
            stack.extend(j.child for j in self.children.get(p, []))
        return out

    def path_parts(self, a: str, b: str) -> list[str]:
        """Parts on the tree path from a to b, inclusive."""
        up_a = [a] + [j.parent for j in reversed(self.ancestors_joints(a))]
        up_b = [b] + [j.parent for j in reversed(self.ancestors_joints(b))]
        common = next(p for p in up_a if p in set(up_b))
        return up_a[: up_a.index(common) + 1] + up_b[: up_b.index(common)][::-1]


def mm(v) -> Vec:
    return (v[0] / 1000.0, v[1] / 1000.0, v[2] / 1000.0)


def load_catalog(path: Path) -> dict[str, dict]:
    return {a["id"]: a for a in json.loads(Path(path).read_text())["actuators"]}


def build_model(spec: dict, catalog: dict[str, dict], overrides: dict | None = None,
                origins: str = "world", mass_source: str = "auto") -> Model:
    """mass_source: "parts" uses part masses only; "auto" (default) scales the non-actuator parts up
    so the total matches spec.estimates.total_mass_kg when that estimate is larger."""
    overrides = overrides or {}
    parts = {p["label"]: p for p in spec["parts"]}
    joints: dict[str, Joint] = {}
    child_joint: dict[str, Joint] = {}
    children: dict[str, list[Joint]] = {label: [] for label in parts}
    warnings: list[str] = []

    drives = {p["drives"]: p for p in spec["parts"] if p.get("drives")}
    for j in spec.get("joints", []):
        if j["type"] == "revolute":
            lim = j.get("limits_deg")
            lim = (math.radians(lim[0]), math.radians(lim[1])) if lim else None
        else:  # spec 0.2: limits_mm; 0.1 specs put prismatic travel in limits_deg
            lim = j.get("limits_mm", j.get("limits_deg"))
            lim = (lim[0] / 1000, lim[1] / 1000) if lim else None
        act_id = j.get("actuator")
        drv = drives.get(j["name"])
        if drv and drv.get("actuator"):
            if act_id is None:
                act_id = drv["actuator"]
            elif act_id != drv["actuator"]:
                warnings.append(f"joint {j['name']} names actuator {act_id} but part {drv['label']} (drives it) is {drv['actuator']}: using the joint's")
        jt = Joint(j["name"], j["type"], j["parent"], j["child"], unit(tuple(j["axis"])), mm(j["origin_mm"]),
                   lim, act_id, j)
        if jt.child in child_joint:
            raise ValueError(f"part {jt.child} is the child of two joints (loops are not supported)")
        joints[jt.name] = jt
        child_joint[jt.child] = jt
        children[jt.parent].append(jt)

    roots = [p for p in parts if p not in child_joint]
    if len(roots) != 1:
        raise ValueError(f"expected one root part, found {roots}")
    root = roots[0]

    if origins == "relative":
        # Resolve offsets into robot-frame positions, parent first.
        def resolve(label: str, base: Vec):
            for jt in children[label]:
                jt.origin = add(base, jt.origin)
                resolve(jt.child, jt.origin)
        resolve(root, (0.0, 0.0, 0.0))
    elif origins != "world":
        raise ValueError("origins must be 'world' or 'relative'")

    def own_origin(label: str) -> Vec:
        return child_joint[label].origin if label in child_joint else (0.0, 0.0, 0.0)

    part_over = overrides.get("parts", {})
    masses: list[Mass] = []
    for label, p in parts.items():
        o = part_over.get(label, {})
        if "mass_kg" in o:
            kg = o["mass_kg"]
        elif p.get("mass_kg") is not None:
            kg = p["mass_kg"]
        elif p.get("actuator"):
            act = catalog.get(p["actuator"])
            if act is None:
                raise ValueError(f"part {label}: unknown actuator {p['actuator']}")
            kg = act["mass_kg"]
        elif p.get("printed", {}).get("grams") is not None:
            kg = p["printed"]["grams"] / 1000.0
        else:
            kg = 0.0
            if label != root:
                warnings.append(f"part {label} has no mass (no mass_kg, printed.grams, actuator or override): counted as 0 kg")
        if "com_mm" in o:
            com = mm(o["com_mm"])
        else:
            kids = [jt.origin for jt in children[label]]
            own = own_origin(label)
            if kids:
                far = scale((sum(k[0] for k in kids), sum(k[1] for k in kids), sum(k[2] for k in kids)), 1 / len(kids))
                com = scale(add(own, far), 0.5)  # midpoint of the link
            else:
                com = own
        if kg > 0:
            masses.append(Mass(label, kg, com, "part"))

    model = Model(spec, root, joints, child_joint, children, masses, warnings)
    parts_kg = sum(m.kg for m in masses)
    est = (spec.get("estimates") or {}).get("total_mass_kg")
    model.mass_info = {"parts_kg": round(parts_kg, 4), "estimate_kg": est, "used_kg": round(parts_kg, 4),
                       "non_actuator_scale": 1.0}
    if est and mass_source == "auto":
        fixed = {lb for lb, p in parts.items() if p.get("actuator") or "mass_kg" in part_over.get(lb, {})
                 or p.get("mass_kg") is not None}
        free = sum(m.kg for m in masses if m.label not in fixed)
        if est > parts_kg * 1.01 and free > 0:
            k = (est - (parts_kg - free)) / free
            for m in masses:
                if m.label not in fixed:
                    m.kg *= k
            model.mass_info.update(used_kg=round(est, 4), non_actuator_scale=round(k, 4))
            warnings.append(f"part masses add up to {parts_kg:.2f} kg but estimates.total_mass_kg is {est} kg: "
                            f"printed parts scaled x{k:.3f} to match (use --mass parts to turn off)")
        elif est < parts_kg * 0.99:
            warnings.append(f"estimates.total_mass_kg ({est} kg) is below the part masses ({parts_kg:.2f} kg): using part masses")
    payload_kg = overrides.get("payload_kg", spec.get("requirements", {}).get("payload_kg", 0.0)) or 0.0
    if payload_kg > 0:
        for label, com in payload_points(model, spec, overrides):
            masses.append(Mass(label, payload_kg, com, "payload"))
    return model


def use_mjcf_inertials(model: Model, mjcf: Path, scale_to_estimate: bool = True) -> None:
    """Replace the part point masses with the MJCF bodies' masses and centres of mass (from the CAD,
    via sim/build.py). Body names must be part labels; link frames are parallel to the root frame and
    sit on their joint origins in the built pose (sim/README.md), so a body's centre of mass in the
    built pose is the sum of the body positions down the tree plus its inertial pos. With
    scale_to_estimate, every body is scaled by estimates.total_mass_kg / MJCF total when the estimate
    is larger (fasteners and wiring spread in proportion; centres of mass unchanged). Payload stays."""
    import xml.etree.ElementTree as ET

    root = ET.parse(mjcf).getroot()
    wb = root.find("worldbody")
    found: list[Mass] = []

    def walk(el, base):
        for b in el.findall("body"):
            pos = tuple(float(x) for x in b.get("pos", "0 0 0").split())
            if b.get("quat") or b.get("euler") or b.get("axisangle") or b.get("xyaxes") or b.get("zaxis"):
                raise ValueError(f"{mjcf}: body {b.get('name')} is rotated; only root-parallel link frames are supported")
            here = add(base, pos)
            inert = b.find("inertial")
            if inert is not None and float(inert.get("mass", "0")) > 0:
                ipos = tuple(float(x) for x in inert.get("pos", "0 0 0").split())
                name = b.get("name")
                if name not in model.children:
                    raise ValueError(f"{mjcf}: body {name} is not a part label of the spec")
                found.append(Mass(name, float(inert.get("mass")), add(here, ipos), "part"))
            walk(b, here)

    walk(wb, (0.0, 0.0, 0.0))
    total = sum(m.kg for m in found)
    payload = [m for m in model.masses if m.what == "payload"]
    est = (model.spec.get("estimates") or {}).get("total_mass_kg")
    k = 1.0
    if scale_to_estimate and est and est > total * 1.01:
        k = est / total
        for m in found:
            m.kg *= k
        model.warnings.append(f"MJCF bodies add up to {total:.2f} kg; scaled x{k:.3f} to estimates.total_mass_kg {est} kg")
    model.masses[:] = found + payload
    model.mass_info.update(parts_kg=round(total, 4), used_kg=round(total * k, 4), non_actuator_scale=None,
                           all_bodies_scale=round(k, 4), source=f"mjcf:{Path(mjcf).name}")


def payload_points(model: Model, spec: dict, overrides: dict) -> list[tuple[str, Vec]]:
    """Where the payload hangs: override, else the deepest parts of each chain (arm end effector).

    Deepest leaves are grouped by parent; each group gets the full payload at the mean of the
    group's origins, attached to the parent (so fingers -> a point between the fingers on the palm).
    Legged robots (biped/humanoid) carry the payload on the root part instead.
    """
    p = overrides.get("payload")
    if p:
        return [(p["part"], mm(p["at_mm"]) if "at_mm" in p else
                 next(m.com for m in model.masses if m.label == p["part"]))]
    if spec.get("morphology") == "biped":
        root_com = next((m.com for m in model.masses if m.label == model.root), (0.0, 0.0, 0.0))
        return [(model.root, root_com)]
    depth = {label: len(model.ancestors_joints(label)) for label in model.children}
    parts = {p["label"]: p for p in spec["parts"]}
    leaves = [l for l in model.children if not model.children[l] and parts[l].get("layer") != "actuators"]
    if spec.get("morphology") == "humanoid":
        # the hands carry it: drop leaves under a leg (feet) and the head's sensors; prefer gripper parts
        leg_tops = {model.ancestors_joints(f)[0].child for f in model.children
                    if f.startswith("foot") and model.ancestors_joints(f)}
        leaves = [l for l in leaves if not any(l in model.subtree(t) for t in leg_tops)
                  and parts[l].get("layer") not in ("sensors", "electronics")]
        hands = [l for l in leaves if parts[l].get("layer") == "gripper"]
        leaves = hands or leaves
    if not leaves:
        return []
    deepest = max(depth[l] for l in leaves)
    groups: dict[str, list[Vec]] = {}
    for l in leaves:
        if depth[l] == deepest:
            groups.setdefault(model.child_joint[l].parent, []).append(model.child_joint[l].origin)
    out = []
    for parent, pts in groups.items():
        n = len(pts)
        out.append((parent, (sum(q[0] for q in pts) / n, sum(q[1] for q in pts) / n, sum(q[2] for q in pts) / n)))
    return out


# ---------------------------------------------------------------- kinematics + statics


def forward(model: Model, q: dict[str, float]) -> dict[str, Tf]:
    """World transform of every part (relative to its zero-pose placement) for joint values q (rad / m)."""
    tf: dict[str, Tf] = {model.root: Tf()}
    stack = [model.root]
    while stack:
        p = stack.pop()
        for jt in model.children[p]:
            T = tf[p]
            v = q.get(jt.name, 0.0)
            if jt.type == "revolute" and v:
                axis_w = matvec(T.R, jt.axis)
                local = rot_about(axis_w, v, T.apply(jt.origin))
                tf[jt.child] = local.then(T)
            elif jt.type == "prismatic" and v:
                tf[jt.child] = Tf(T.R, add(T.t, scale(matvec(T.R, jt.axis), v)))
            else:
                tf[jt.child] = T
            stack.append(jt.child)
    return tf


def placed(model: Model, q: dict[str, float], base: str) -> dict[str, Tf]:
    """Part transforms with `base` held at its zero-pose placement (a stance foot stays flat on the
    ground and everything else moves around it); gravity stays -Z."""
    tf = forward(model, q)
    if base == model.root:
        return tf
    inv = tf[base].inverse()
    return {k: inv.then(v) for k, v in tf.items()}


def centre_of_mass(model: Model, tf: dict[str, Tf]) -> Vec:
    total = sum(m.kg for m in model.masses)
    acc = (0.0, 0.0, 0.0)
    for m in model.masses:
        acc = add(acc, scale(tf[m.label].apply(m.com), m.kg))
    return scale(acc, 1.0 / total) if total else acc


def footprint(model: Model, label: str, overrides: dict | None = None) -> tuple[float, float, float, float]:
    """(centre x, centre y, half length, half width) in m of a stance part's sole, zero pose.
    From overrides {"feet": {label: {"size_mm": [L, W], "offset_mm": [dx, dy]}}} (sole centre relative
    to the foot joint's origin) or "center_mm": [x, y] (absolute); otherwise centred
    under the part's joint origin with L = 0.25 x height_mm and W = L / 2 (warned)."""
    f = (overrides or {}).get("feet", {}).get(label)
    origin = model.child_joint[label].origin if label in model.child_joint else (0.0, 0.0, 0.0)
    if f:
        L, W = f["size_mm"]
        if "center_mm" in f:  # absolute, robot frame
            c = mm(list(f["center_mm"]) + [0])
        elif "offset_mm" in f:  # from the foot's joint origin: follows geometry changes
            c = add(origin, mm(list(f["offset_mm"]) + [0]))
        else:
            c = origin
        return (c[0], c[1], L / 2000.0, W / 2000.0)
    h = model.spec.get("requirements", {}).get("height_mm")
    if not h:
        raise ValueError(f"no footprint for stance part {label}: give overrides feet.{label}.size_mm or requirements.height_mm")
    L = 0.25 * h
    model.warnings.append(f"stance part {label}: no footprint given, assumed {L:.0f} x {L / 2:.0f} mm centred under its joint")
    return (origin[0], origin[1], L / 2000.0, L / 4000.0)


def load_side(model: Model, jt: Joint, base: str) -> set[str]:
    """Parts on the side of `jt` that does not contain `base` (the part fixed to the world)."""
    below = model.subtree(jt.child)
    return set(model.children) - below if base in below else below


def joint_loads(model: Model, q: dict[str, float], base: str | None = None) -> dict[str, dict]:
    """Gravity torque (N·m, revolute) or force (N, prismatic) each joint holds at pose q, plus
    the point-mass inertia about its axis (kg·m^2) for the dynamic term."""
    base = base or model.root
    tf = placed(model, q, base)
    gvec = (0.0, 0.0, -G)
    out = {}
    for jt in model.joints.values():
        if jt.type == "fixed":
            continue
        side = load_side(model, jt, base)
        T = tf[jt.parent]
        axis_w = matvec(T.R, jt.axis)
        pivot = T.apply(jt.origin)
        moment, force, inertia = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0
        for m in model.masses:
            if m.label not in side:
                continue
            c = tf[m.label].apply(m.com)
            f = scale(gvec, m.kg)
            r = sub(c, pivot)
            moment = add(moment, cross(r, f))
            force = add(force, f)
            r_perp = sub(r, scale(axis_w, dot(r, axis_w)))
            inertia += m.kg * dot(r_perp, r_perp)
        if jt.type == "revolute":
            out[jt.name] = {"torque_nm": dot(moment, axis_w), "inertia_kgm2": inertia}
        else:
            out[jt.name] = {"force_n": dot(force, axis_w), "mass_kg": -force[2] / G if force[2] else 0.0}
    return out


def static_bound(model: Model, base: str | None = None) -> dict[str, float]:
    """Pose-independent upper bound on gravity torque: sum of m*g*L, where L is the length of the
    kinematic path from the joint through the intermediate joint origins to the mass."""
    base = base or model.root
    out = {}
    for jt in model.joints.values():
        if jt.type != "revolute":
            continue
        side = load_side(model, jt, base)
        total = 0.0
        for m in model.masses:
            if m.label not in side:
                continue
            path = model.path_parts(jt.child if jt.child in side else jt.parent, m.label)
            pts = [jt.origin]
            for a, b in zip(path, path[1:]):
                link = model.child_joint[b] if model.child_joint.get(b) and model.child_joint[b].parent == a else model.child_joint[a]
                pts.append(link.origin)
            pts.append(m.com)
            L = sum(norm(sub(b, a)) for a, b in zip(pts, pts[1:]))
            total += m.kg * G * L
        out[jt.name] = total
    return out


# ---------------------------------------------------------------- poses


def deg_pose(model: Model, q_deg: dict[str, float]) -> dict[str, float]:
    q = {}
    for name, v in q_deg.items():
        jt = model.joints.get(name)
        if jt is None:
            raise ValueError(f"pose names unknown joint {name}")
        q[name] = math.radians(v) if jt.type == "revolute" else v / 1000.0
    return q


def sweep_poses(model: Model, steps: int = 7, max_poses: int = 20000, seed: int = 0) -> list[dict[str, float]]:
    """Poses spanning the revolute joints' limits: a full grid when it fits in max_poses, else
    a seeded random sample (always including the zero pose and every grid corner per joint)."""
    revs = [j for j in model.joints.values() if j.type == "revolute" and j.limits]
    axes = []
    for j in revs:
        lo, hi = j.limits
        vals = {lo + (hi - lo) * k / (steps - 1) for k in range(steps)}
        if lo < 0 < hi:
            vals.add(0.0)
        axes.append(sorted(vals))
    total = math.prod(len(a) for a in axes) if axes else 1
    if total <= max_poses:
        return [dict(zip([j.name for j in revs], combo)) for combo in itertools.product(*axes)]
    rng = random.Random(seed)
    poses = [{}]
    for _ in range(max_poses - 1):
        poses.append({j.name: rng.choice(a) for j, a in zip(revs, axes)})
    return poses


def trajectory_frames(model: Model, traj: dict) -> list[tuple[dict[str, float], dict[str, float]]]:
    """(q, qdd) per frame from {"dt_s": .., "frames": [{joint: deg|mm}, ...]} (or frames with "t_s"),
    using central differences (one-sided at the ends)."""
    frames = traj["frames"]
    if "dt_s" in traj:
        ts = [k * traj["dt_s"] for k in range(len(frames))]
        frames = [{k: v for k, v in f.items()} for f in frames]
    else:
        ts = [f["t_s"] for f in frames]
        frames = [{k: v for k, v in f.items() if k != "t_s"} for f in frames]
    qs = [deg_pose(model, f) for f in frames]
    names = sorted({n for q in qs for n in q})
    out = []
    n = len(qs)
    for k in range(n):
        a, b, c = (max(k - 1, 0), k, min(k + 1, n - 1))
        if n < 3:
            qdd = {nm: 0.0 for nm in names}
        else:
            if k == 0:
                a, b, c = 0, 1, 2
            elif k == n - 1:
                a, b, c = n - 3, n - 2, n - 1
            h1, h2 = ts[b] - ts[a], ts[c] - ts[b]
            qdd = {}
            for nm in names:
                qa, qb, qc = (qs[i].get(nm, 0.0) for i in (a, b, c))
                qdd[nm] = 2 * ((qc - qb) / h2 - (qb - qa) / h1) / (h1 + h2)
        out.append((qs[k], qdd))
    return out


# ---------------------------------------------------------------- contact poses (realistic set)
#
# A contact pose keeps the root (pelvis) upright and fixed, with one or both feet flat on the
# ground. Ground reactions are vertical forces at a centre of pressure (CoP) under each foot in
# contact. Joints between the root and a foot in contact are loaded from the foot side (ground
# reaction minus the masses below the joint); every other joint holds what hangs from it.


def leg_chain(model: Model, foot: str) -> list[Joint]:
    return model.ancestors_joints(foot)


def lean_joints(model: Model, foot: str) -> dict[str, Joint]:
    """The stance leg's hip and ankle roll/pitch joints (axes along X and Y), used to lean the body
    over the foot while keeping the pelvis upright and the foot flat."""
    chain = [j for j in leg_chain(model, foot) if j.type == "revolute"]
    rolls = [j for j in chain if abs(j.axis[0]) > 0.9]
    pitches = [j for j in chain if abs(j.axis[1]) > 0.9]
    if len(rolls) < 2 or len(pitches) < 2:
        raise ValueError(f"leg to {foot} needs two roll and two pitch joints to lean (found {len(rolls)} / {len(pitches)})")
    return {"hip_roll": rolls[0], "ankle_roll": rolls[-1], "hip_pitch": pitches[0], "ankle_pitch": pitches[-1]}


def sole_centre_world(model: Model, tf: dict[str, Tf], foot: str, fp: tuple) -> Vec:
    z = tf[foot].apply((fp[0], fp[1], 0.0))
    return z


def foot_tilt_deg(tf: dict[str, Tf], foot: str) -> float:
    """Angle between the foot's up axis and world +Z."""
    up = matvec(tf[foot].R, (0.0, 0.0, 1.0))
    return math.degrees(math.acos(max(-1.0, min(1.0, up[2]))))


def auto_balance(model: Model, q: dict[str, float], foot: str, fp: tuple, iters: int = 30) -> tuple[dict[str, float], float]:
    """Lean the stance leg (ankle roll/pitch by (a, b), hip roll/pitch by (-a, -b)) until the CoM is
    over the sole centre. Returns the new pose and the remaining horizontal offset (m)."""
    lj = lean_joints(model, foot)

    def apply(ab):
        a, b = ab
        qq = dict(q)
        qq[lj["ankle_roll"].name] = qq.get(lj["ankle_roll"].name, 0.0) + a
        qq[lj["hip_roll"].name] = qq.get(lj["hip_roll"].name, 0.0) - a
        qq[lj["ankle_pitch"].name] = qq.get(lj["ankle_pitch"].name, 0.0) + b
        qq[lj["hip_pitch"].name] = qq.get(lj["hip_pitch"].name, 0.0) - b
        return qq

    def err(ab):
        qq = apply(ab)
        tf = forward(model, qq)
        c = centre_of_mass(model, tf)
        s = sole_centre_world(model, tf, foot, fp)
        return (c[0] - s[0], c[1] - s[1])

    ab = [0.0, 0.0]
    e = err(ab)
    h = 1e-4
    for _ in range(iters):
        if math.hypot(*e) < 1e-6:
            break
        ea, eb = err((ab[0] + h, ab[1])), err((ab[0], ab[1] + h))
        J = ((ea[0] - e[0]) / h, (eb[0] - e[0]) / h), ((ea[1] - e[1]) / h, (eb[1] - e[1]) / h)
        det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
        if abs(det) < 1e-12:
            break
        da = (J[1][1] * e[0] - J[0][1] * e[1]) / det
        db = (-J[1][0] * e[0] + J[0][0] * e[1]) / det
        ab = [ab[0] - da, ab[1] - db]
        e = err(ab)
    return apply(ab), math.hypot(*e)


def contact_loads(model: Model, q: dict[str, float], feet: list[str], soles: dict[str, tuple],
                  cop_offset: tuple[float, float] | None = None) -> tuple[dict[str, dict], dict]:
    """Joint loads for a contact pose, plus diagnostics (forces, CoP inside the soles, foot tilt).

    cop_offset (single support only): put the CoP at the sole centre + (dx, dy) m instead of under
    the CoM. The ground force then gets the horizontal part of a linear inverted pendulum,
    F_h = W (c - p) / z_c, which is what a balancing robot feels when it shifts its CoP."""
    tf = forward(model, q)
    W = sum(m.kg for m in model.masses) * G
    com = centre_of_mass(model, tf)
    centres = {f: sole_centre_world(model, tf, f, soles[f]) for f in feet}
    grf_h = (0.0, 0.0)
    if len(feet) == 1:
        lam = {feet[0]: 1.0}
        cop = {feet[0]: (com[0], com[1], centres[feet[0]][2])}
        if cop_offset:
            c0 = centres[feet[0]]
            p = (c0[0] + cop_offset[0], c0[1] + cop_offset[1], c0[2])
            zc = com[2] - c0[2]
            grf_h = (W * (com[0] - p[0]) / zc, W * (com[1] - p[1]) / zc)
            cop = {feet[0]: p}
    elif len(feet) == 2:
        f1, f2 = feet
        c1, c2 = centres[f1], centres[f2]
        d = sub(c1, c2)
        dd = d[0] ** 2 + d[1] ** 2
        t = 0.5 if dd == 0 else ((com[0] - c2[0]) * d[0] + (com[1] - c2[1]) * d[1]) / dd
        t = max(0.0, min(1.0, t))
        lam = {f1: t, f2: 1 - t}
        avg = add(scale(c1, t), scale(c2, 1 - t))
        shift = (com[0] - avg[0], com[1] - avg[1], 0.0)
        cop = {f: add(centres[f], shift) for f in feet}
    else:
        raise ValueError("contact poses support one or two feet")
    diag = {"forces_n": {f: round(lam[f] * W, 2) for f in feet}, "cop_inside": True,
            "foot_tilt_deg": {f: round(foot_tilt_deg(tf, f), 2) for f in feet},
            "com_mm": [round(c * 1000, 1) for c in com]}
    zs = [centres[f][2] for f in feet]
    diag["sole_height_spread_mm"] = round((max(zs) - min(zs)) * 1000, 2)
    for f in feet:
        local = tf[f].inverse().apply(cop[f])
        fp = soles[f]
        inside = abs(local[0] - fp[0]) <= fp[2] + 1e-9 and abs(local[1] - fp[1]) <= fp[3] + 1e-9
        if lam[f] > 1e-9 and not inside:
            diag["cop_inside"] = False
    leg_of: dict[str, str] = {}
    for f in feet:
        for j in leg_chain(model, f):
            leg_of[j.name] = f
    gvec = (0.0, 0.0, -G)
    out = {}
    for jt in model.joints.values():
        if jt.type == "fixed":
            continue
        T = tf[jt.parent]
        axis_w = matvec(T.R, jt.axis)
        pivot = T.apply(jt.origin)
        f = leg_of.get(jt.name)
        side = model.subtree(jt.child)  # parts below the joint (root is the upper body)
        moment = (0.0, 0.0, 0.0)
        if f:
            moment = cross(sub(cop[f], pivot), (grf_h[0], grf_h[1], lam[f] * W))
        for m in model.masses:
            if m.label in side:
                moment = add(moment, cross(sub(tf[m.label].apply(m.com), pivot), scale(gvec, m.kg)))
        if jt.type == "revolute":
            out[jt.name] = {"torque_nm": dot(moment, axis_w), "inertia_kgm2": 0.0}
        else:
            out[jt.name] = {"force_n": 0.0}
    return out, diag


def run_pose_set(model: Model, pose_set: list[dict], soles: dict[str, tuple], cop_excursion: float = 0.0) -> list[dict]:
    """Evaluate named contact poses: {"name", "contact": [feet], "q_deg", "balance": "auto"|"none"}.
    A pose with no contact is evaluated hanging from the root. With cop_excursion > 0, every
    single-support pose is also evaluated with its CoP moved to that fraction of the sole's
    half-length (toe, heel) and half-width (outer, inner edge): poses named "<name>@cop_toe" etc."""
    results = []
    for p in pose_set:
        q = deg_pose(model, p.get("q_deg", {}))
        feet = p.get("contact", [])
        info: dict = {"name": p["name"], "contact": feet, "description": p.get("description", "")}
        if len(feet) == 1 and p.get("balance", "auto") == "auto":
            q, resid = auto_balance(model, q, feet[0], soles[feet[0]])
            info["balance_residual_mm"] = round(resid * 1000, 3)
        info["q_deg"] = {k: round(math.degrees(v), 2) for k, v in q.items() if abs(v) > 1e-9}
        info["q"] = dict(q)  # exact radians / metres (dropped from the report)
        over = []
        for name, v in q.items():
            jt = model.joints[name]
            if jt.limits and not (jt.limits[0] - 1e-9 <= v <= jt.limits[1] + 1e-9):
                over.append(name)
        info["outside_limits"] = over
        if feet:
            loads, diag = contact_loads(model, q, feet, soles)
            info.update(diag)
            info["tilted_feet"] = [f for f, t in diag["foot_tilt_deg"].items() if t > 1.0]
        else:
            loads = joint_loads(model, q, model.root)
        info["valid"] = bool(not over and info.get("cop_inside", True) and not info.get("tilted_feet")
                             and info.get("sole_height_spread_mm", 0.0) <= 3.0)
        info["loads"] = loads
        results.append(info)
        if feet and len(feet) == 1 and cop_excursion > 0 and info["valid"]:
            f = feet[0]
            fp = soles[f]
            tf = forward(model, q)
            fx = matvec(tf[f].R, (1.0, 0.0, 0.0))
            fy = matvec(tf[f].R, (0.0, 1.0, 0.0))
            for tag, (ax, ay) in (("toe", (1, 0)), ("heel", (-1, 0)), ("left_edge", (0, 1)), ("right_edge", (0, -1))):
                dx = ax * cop_excursion * fp[2]
                dy = ay * cop_excursion * fp[3]
                off = (fx[0] * dx + fy[0] * dy, fx[1] * dx + fy[1] * dy)
                l2, d2 = contact_loads(model, q, feet, soles, off)
                results.append({**{k: v for k, v in info.items() if k not in ("loads", "name", "description")},
                                "cop_offset_mm": [round(off[0] * 1000, 3), round(off[1] * 1000, 3)],
                                "name": f"{p['name']}@cop_{tag}",
                                "description": f"{p['name']} with the CoP at {cop_excursion:.0%} towards the {tag.replace('_', ' ')}",
                                **d2, "loads": l2})
    return results


# ---------------------------------------------------------------- sizing

FORMAT = "daedalus-sizing"
FORMAT_VERSION = "1.0"


def capacity(act: dict, basis: str) -> tuple[float, str]:
    if basis == "rated" and act.get("rated_torque_nm") is not None:
        return act["rated_torque_nm"], "rated"
    return act["peak_torque_nm"], "peak"


def passing(catalog: dict[str, dict], required: float, target: float, basis: str,
            verified_only: bool = False) -> list[dict]:
    """Catalog actuators that pass, lightest first."""
    ok = []
    for a in catalog.values():
        if verified_only and not a.get("verified"):
            continue
        cap, _ = capacity(a, basis)
        if cap >= required * target:
            ok.append(a)
    return sorted(ok, key=lambda a: (a["mass_kg"], capacity(a, basis)[0]))


def suggest(catalog: dict[str, dict], required: float, target: float, basis: str,
            verified_only: bool = False) -> str | None:
    ok = passing(catalog, required, target, basis, verified_only)
    return ok[0]["id"] if ok else None


def recommend(catalog: dict[str, dict], current: str | None, required: float, target: float, basis: str) -> dict:
    """Pick an actuator for a joint and say why. Prefers keeping the current one when it passes,
    then the lightest verified one that passes, then the lightest unverified one."""
    need = required * target
    if required < 1e-9:
        return {"id": current, "reason": "no static load: keep the current choice and size it from a motion (trajectory or MuJoCo)"}
    cur = catalog.get(current) if current else None
    ver = passing(catalog, required, target, basis, verified_only=True)
    anyp = passing(catalog, required, target, basis)
    if cur:
        cap, used = capacity(cur, basis)
        if cap >= need:
            lighter = [a for a in ver if a["mass_kg"] < cur["mass_kg"] and a["id"] != cur["id"]]
            why = f"keep: {cap} N·m {used} gives {cap / required:.2f}x (needs {need:.2f} N·m at {target}x)"
            if not cur.get("verified"):
                alt = ver[0] if ver else None
                why += "; not verified against an official datasheet" + (f", verified alternative {alt['id']}" if alt else "")
            elif lighter:
                why += f"; lighter {lighter[0]['id']} ({lighter[0]['mass_kg']} kg) would also pass"
            return {"id": cur["id"], "reason": why}
    pick = ver[0] if ver else (anyp[0] if anyp else None)
    if pick is None:
        return {"id": None, "reason": f"nothing in the catalog gives {need:.2f} N·m {basis}"}
    cap, used = capacity(pick, basis)
    why = f"needs {need:.2f} N·m {basis} at {target}x; {pick['id']} gives {cap} N·m ({cap / required:.2f}x), {pick['mass_kg']} kg"
    if cur:
        ccap, cused = capacity(cur, basis)
        why = f"{cur['id']} gives only {ccap} N·m {cused} ({ccap / required:.2f}x); " + why
        dm = pick["mass_kg"] - cur["mass_kg"]
        why += f" ({'+' if dm >= 0 else ''}{dm:.2f} kg)"
    if not pick.get("verified"):
        why += "; only unverified catalog entries pass"
    return {"id": pick["id"], "reason": why}


@dataclass
class Options:
    basis: str = "rated"  # "rated" or "peak"
    sweep: bool = True
    steps: int = 7
    max_poses: int = 20000
    stances: list[str] | None = None  # parts fixed to the ground; default: root (or feet for legged)
    verified_only: bool = False
    balance: bool = True  # for a stance part other than the root, keep only poses with the CoM over its sole
    overrides: dict | None = None  # for footprints
    required_from: str = "auto"  # "auto": realistic set when given, else envelope; or "envelope" / "realistic"
    cop_excursion: float = 0.0  # single-support CoP shift as a fraction of the half-sole (pose sets)


def default_stances(model: Model) -> list[str]:
    if model.spec.get("morphology") in ("biped", "humanoid"):
        feet = [p for p in model.children if p.startswith("foot")]
        if feet:
            return feet
    return [model.root]


class Transmissions:
    """Joints driven through a linkage (spec `transmissions`, Wave 4): the worst signed motor torque per pose set.

    rsu_ankle: tau_motor = J^-T (tau_roll, tau_pitch) at the pose's ankle angles (engine/ankle/rsu.py). The joints'
    own rows say "transmission"; each motor gets a row of type "transmission_motor" sized like a joint.
    """

    def __init__(self, model: Model):
        self.items = []
        self.joint_of: dict[str, str] = {}
        for t in model.spec.get("transmissions", []) or []:
            if t.get("type") != "rsu_ankle":
                model.warnings.append(f"transmission {t.get('name')}: type {t.get('type')} is not supported; not sized")
                continue
            jr, jp = t["joints"]["roll"], t["joints"]["pitch"]
            missing = [j for j in (jr, jp) if j not in model.joints]
            if missing:
                raise ValueError(f"transmission {t['name']}: unknown joints {missing}")
            for j in (jr, jp):
                self.joint_of[j] = t["name"]
            names = [l.get("motor_joint") or f"{t['name']}_{l.get('name', i)}" for i, l in enumerate(t["legs"])]
            self.items.append({"t": t, "ankle": rsu.from_transmission(t), "roll": jr, "pitch": jp, "names": names,
                               "worst": {"envelope": [None, None], "realistic": [None, None]}})

    def motors_of(self, name):
        return next(it["names"] for it in self.items if it["t"]["name"] == name)

    def add(self, kind, pose, stance, q, loads, qdd):
        for it in self.items:
            lr, lp = loads.get(it["roll"]), loads.get(it["pitch"])
            if not lr or not lp or "torque_nm" not in lr or "torque_nm" not in lp:
                continue
            roll, pitch = q.get(it["roll"], 0.0), q.get(it["pitch"], 0.0)
            tr = lr["torque_nm"] + lr.get("inertia_kgm2", 0.0) * qdd.get(it["roll"], 0.0)
            tp = lp["torque_nm"] + lp.get("inertia_kgm2", 0.0) * qdd.get(it["pitch"], 0.0)
            try:
                tm = it["ankle"].motor_torques(roll, pitch, tr, tp)
            except ValueError as e:   # outside the linkage's workspace
                it.setdefault("errors", []).append(f"{pose}: {e}")
                continue
            for i, v in enumerate(tm):
                w = it["worst"][kind][i]
                if w is None or abs(v) > w["torque_nm"]:
                    it["worst"][kind][i] = {"torque_nm": round(abs(v), 4), "pose": pose, "stance": stance,
                                            "joint_torques_nm": {it["roll"]: round(tr, 4), it["pitch"]: round(tp, 4)},
                                            "q_deg": {it["roll"]: round(math.degrees(roll), 2),
                                                      it["pitch"]: round(math.degrees(pitch), 2)}}

    def rows(self, catalog, source, target, basis, have_poses):
        out = []
        for it in self.items:
            t = it["t"]
            for leg in t["legs"]:
                if leg["actuator"] not in catalog:
                    raise ValueError(f"transmission {t['name']}: unknown actuator {leg['actuator']}")
            for i, name in enumerate(it["names"]):
                leg = t["legs"][i]
                env = it["worst"]["envelope"][i] or {"torque_nm": 0.0, "pose": "zero", "stance": None}
                real = it["worst"]["realistic"][i] if have_poses else None
                if have_poses and real is None:
                    real = {"torque_nm": 0.0, "pose": None}
                req = real["torque_nm"] if source == "realistic" and real else env["torque_nm"]
                act = catalog[leg["actuator"]]
                cap, used = capacity(act, basis)
                row = {"joint": name, "type": "transmission_motor", "actuator": leg["actuator"],
                       "spec_required_torque_nm": None, "required_torque_nm": round(req, 4),
                       "required_source": source if source in ("envelope", "realistic") else "envelope",
                       "envelope": env, "realistic": real, "zero_pose_nm": None, "bound_nm": None,
                       "capacity": {"rated_nm": act.get("rated_torque_nm"), "peak_nm": act["peak_torque_nm"],
                                    "basis": used, "value_nm": cap, "verified": bool(act.get("verified"))},
                       "margin": round(cap / req, 3) if req > 1e-9 else None,
                       "peak_margin": round(act["peak_torque_nm"] / req, 3) if req > 1e-9 else None,
                       "status": "pass" if req <= 1e-9 or cap / req >= target else "fail",
                       "recommended": recommend(catalog, leg["actuator"], req, target, basis),
                       "transmission": {"name": t["name"], "joints": t["joints"], "leg": leg.get("name", i)},
                       "note": (f"motor of the {t['type']} transmission {t['name']}: tau_motor = J^-T "
                                f"(tau_{it['roll']}, tau_{it['pitch']}) at each pose")}
                if it.get("errors"):
                    row["note"] += f"; {len(it['errors'])} poses outside the linkage's workspace (first: {it['errors'][0]})"
                out.append(row)
        return out


def size(model: Model, catalog: dict[str, dict], poses: list[dict] | None = None,
         trajectory: dict | None = None, opts: Options | None = None,
         mujoco_torques: dict[str, float] | None = None, pose_set: list[dict] | None = None,
         inputs: dict | None = None) -> dict:
    """Run the sizing. Returns a report in the daedalus-sizing 1.0 format (sizing-report.schema.json)."""
    opts = opts or Options()
    target = model.spec.get("requirements", {}).get("torque_margin_target", 1.5)
    stances = opts.stances or default_stances(model)

    # --- envelope: zero pose, given poses, limit sweep, trajectory, for every stance
    evaluated: list[tuple[str, dict[str, float], dict[str, float]]] = [("zero", {}, {})]
    for i, p in enumerate(poses or []):
        evaluated.append((p.get("name", f"pose{i}"), deg_pose(model, p.get("q_deg", {})), {}))
    if opts.sweep:
        evaluated += [("sweep", q, {}) for q in sweep_poses(model, opts.steps, opts.max_poses)]
    if trajectory:
        evaluated += [(f"traj{k}", q, qdd) for k, (q, qdd) in enumerate(trajectory_frames(model, trajectory))]

    worst: dict[str, dict] = {}
    zero: dict[str, float] = {}
    balanced: dict[str, int] = {}
    trans = Transmissions(model)
    for base in stances:
        check = opts.balance and base != model.root
        fp = footprint(model, base, opts.overrides) if check else None
        balanced[base] = 0
        for name, q, qdd in evaluated:
            ok = True
            if fp:
                c = centre_of_mass(model, placed(model, q, base))
                ok = abs(c[0] - fp[0]) <= fp[2] and abs(c[1] - fp[1]) <= fp[3]
            balanced[base] += ok
            if not ok and name != "zero":
                continue
            loads = joint_loads(model, q, base)
            for jn, ld in loads.items():
                if "torque_nm" in ld:
                    val = abs(ld["torque_nm"]) + ld["inertia_kgm2"] * abs(qdd.get(jn, 0.0))
                else:
                    val = abs(ld["force_n"])
                if name == "zero":
                    zero[jn] = max(zero.get(jn, 0.0), val)
                    if not ok:
                        continue
                if jn not in worst or val > worst[jn]["value"]:
                    worst[jn] = {"value": val, "pose": name, "stance": base,
                                 "q_deg": {k: round(math.degrees(v), 2) for k, v in q.items() if v}}
            trans.add("envelope", name, base, q, loads, qdd)
    for base, n in balanced.items():
        if opts.balance and base != model.root and n == 0:
            model.warnings.append(f"stance {base}: no evaluated pose keeps the CoM over the sole; its loads are not counted")
    bounds: dict[str, float] = {}
    for base in stances:
        for k, v in static_bound(model, base).items():
            bounds[k] = max(bounds.get(k, 0.0), v)

    # --- realistic set: named contact poses
    real_worst: dict[str, dict] = {}
    pose_reports: list[dict] = []
    if pose_set:
        feet = sorted({f for p in pose_set for f in p.get("contact", [])})
        soles = {f: footprint(model, f, opts.overrides) for f in feet}
        for r in run_pose_set(model, pose_set, soles, opts.cop_excursion):
            loads = r.pop("loads")
            q_exact = r.pop("q", None) or {}
            pose_reports.append(r)
            if not r["valid"]:
                model.warnings.append(f"pose {r['name']} is not valid (limits {r['outside_limits']}, CoP inside "
                                      f"{r.get('cop_inside', True)}, tilted feet {r.get('tilted_feet', [])}): not counted")
                continue
            for jn, ld in loads.items():
                if "torque_nm" not in ld:
                    continue
                v = abs(ld["torque_nm"])
                if jn not in real_worst or v > real_worst[jn]["torque_nm"]:
                    real_worst[jn] = {"torque_nm": round(v, 4), "pose": r["name"]}
            trans.add("realistic", r["name"], None, q_exact, loads, {})
            # holding torque the actuator applies (MuJoCo's sign): minus the load moment
            r["torques_nm"] = {jn: round(-ld["torque_nm"], 4) + 0.0 for jn, ld in loads.items() if "torque_nm" in ld}

    source = opts.required_from
    if source == "auto":
        source = "realistic" if real_worst else "envelope"
    if source == "realistic" and not real_worst:
        raise ValueError("required_from=realistic needs a pose set")

    rows = []
    for jt in model.joints.values():
        if jt.type == "fixed":
            continue
        w = worst.get(jt.name, {"value": 0.0, "pose": "zero", "stance": stances[0], "q_deg": {}})
        row = {"joint": jt.name, "type": jt.type, "actuator": jt.actuator,
               "spec_required_torque_nm": jt.raw.get("required_torque_nm"),
               "required_torque_nm": None, "required_source": None,
               "envelope": None, "realistic": None, "zero_pose_nm": None, "bound_nm": None,
               "capacity": None, "margin": None, "peak_margin": None,
               "status": None, "recommended": None, "note": None}
        if jt.type == "prismatic":
            row.update({"envelope": {"axial_force_n": round(w["value"], 4), "pose": w["pose"],
                                     "stance": w["stance"], "q_deg": w["q_deg"]},
                        "status": "not_sized",
                        "note": "prismatic: gravity load along the axis only; grip force and transmission are not in the spec"})
            rows.append(row)
            continue
        env = round(w["value"], 4)
        row["envelope"] = {"torque_nm": env, "pose": w["pose"], "stance": w["stance"], "q_deg": w["q_deg"]}
        row["realistic"] = real_worst.get(jt.name) if pose_set else None
        if pose_set and row["realistic"] is None:
            row["realistic"] = {"torque_nm": 0.0, "pose": None}
        req = row["realistic"]["torque_nm"] if source == "realistic" else env
        row["required_source"] = source
        if mujoco_torques and jt.name in mujoco_torques:
            req = mujoco_torques[jt.name]
            row["required_source"] = "mujoco"
        row.update({"required_torque_nm": round(req, 4), "zero_pose_nm": round(zero.get(jt.name, 0.0), 4),
                    "bound_nm": round(bounds.get(jt.name, 0.0), 4)})
        if jt.name in trans.joint_of:
            row["status"] = "transmission"
            row["transmission"] = {"name": trans.joint_of[jt.name]}
            row["note"] = (f"driven through transmission {trans.joint_of[jt.name]}: sized at its motors "
                           f"({', '.join(trans.motors_of(trans.joint_of[jt.name]))})")
            row["recommended"] = None
            rows.append(row)
            continue
        if jt.actuator:
            act = catalog.get(jt.actuator)
            if act is None:
                raise ValueError(f"joint {jt.name}: unknown actuator {jt.actuator}")
            red = ((opts.overrides or {}).get("reductions") or {}).get(jt.name)
            if red:                                        # a belt or gear between the motor and the joint: torque at the joint
                k = red["ratio"] * red.get("efficiency", 1.0)
                act = act | {q: act[q] * k for q in ("rated_torque_nm", "peak_torque_nm") if act.get(q) is not None}
                row["note"] = f"through a {red['ratio']:g}:1 reduction at {red.get('efficiency', 1.0):.0%} efficiency; torques are at the joint"
            cap, used = capacity(act, opts.basis)
            row["capacity"] = {"rated_nm": act.get("rated_torque_nm"), "peak_nm": act["peak_torque_nm"],
                               "basis": used, "value_nm": cap, "verified": bool(act.get("verified"))}
            if req > 1e-9:
                row["margin"] = round(cap / req, 3)
                row["peak_margin"] = round(act["peak_torque_nm"] / req, 3)
            row["status"] = "pass" if req <= 1e-9 or cap / req >= target else "fail"
        else:
            row["status"] = "no_actuator"
        if req < 1e-9:
            row["note"] = "no gravity load in any pose (axis parallel to gravity?): size it from a trajectory or MuJoCo"
        geared = catalog | {jt.actuator: act} if jt.actuator and ((opts.overrides or {}).get("reductions") or {}).get(jt.name) else catalog
        rec = recommend(geared, jt.actuator, req, target, opts.basis)
        if rec["id"] and env > 1e-9:
            rc, _ = capacity(catalog[rec["id"]], opts.basis)
            rec["covers_envelope"] = rc >= env
            ev = passing(catalog, env, 1.0, opts.basis, verified_only=True)
            rec["envelope_option"] = ev[0]["id"] if ev else None
        else:
            rec["covers_envelope"] = None
            rec["envelope_option"] = None
        row["recommended"] = rec
        rows.append(row)

    rows += trans.rows(catalog, source, target, opts.basis, bool(pose_set))

    return {
        "format": FORMAT,
        "format_version": FORMAT_VERSION,
        "robot": model.spec["id"],
        "spec_version": model.spec.get("spec_version"),
        "inputs": inputs or {},
        "settings": {"basis": opts.basis, "torque_margin_target": target, "sweep": opts.sweep,
                     "sweep_steps": opts.steps, "max_poses": opts.max_poses, "balance": opts.balance,
                     "required_from": source, "cop_excursion": opts.cop_excursion},
        "mass": model.mass_info,
        "payload": [{"part": m.label, "kg": m.kg, "at_mm": [round(c * 1000, 1) for c in m.com]}
                    for m in model.masses if m.what == "payload"],
        "envelope": {"stances": stances, "poses_evaluated": len(evaluated) * len(stances),
                     "balanced_poses": balanced if opts.balance and any(b != model.root for b in stances) else None},
        "poses": pose_reports,
        "joints": rows,
        "summary": {
            "joints_sized": sum(1 for r in rows if r["required_torque_nm"] is not None),
            "pass": sum(1 for r in rows if r["status"] == "pass"),
            "fail": sum(1 for r in rows if r["status"] == "fail"),
            "not_sized": sum(1 for r in rows if r["status"] == "not_sized"),
            "failing_joints": [r["joint"] for r in rows if r["status"] == "fail"],
        },
        "warnings": list(dict.fromkeys(model.warnings)),
    }


def sized_spec(spec: dict, report: dict) -> dict:
    """A copy of the spec with required_torque_nm filled in for revolute joints."""
    out = json.loads(json.dumps(spec))
    req = {r["joint"]: r["required_torque_nm"] for r in report["joints"] if r["required_torque_nm"] is not None}
    for j in out.get("joints", []):
        if j["name"] in req:
            j["required_torque_nm"] = round(req[j["name"]], 3)
    return out


def markdown(report: dict) -> str:
    s = report["settings"]
    env = report["envelope"]
    lines = [f"Sizing `{report['robot']}`: {s['basis']} torque, margin target {s['torque_margin_target']}, "
             f"required from {s['required_from']}, {report['mass']['used_kg']} kg, "
             f"{env['poses_evaluated']} envelope poses (stance {', '.join(env['stances'])})"
             + (f", balanced {env['balanced_poses']}" if env.get("balanced_poses") else ""),
             "",
             "| joint | spec | envelope | realistic (pose) | required | actuator | capacity | margin | status | recommended |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for r in report["joints"]:
        if r["type"] == "prismatic":
            lines.append(f"| {r['joint']} | {r['spec_required_torque_nm']} | {r['envelope']['axial_force_n']} N axial | | | "
                         f"{r['actuator'] or ''} | | | not sized | |")
            continue
        real = r["realistic"]
        rs = f"{real['torque_nm']:.2f} ({real['pose']})" if real else ""
        cap = f"{r['capacity']['value_nm']} {r['capacity']['basis']}" if r["capacity"] else ""
        m = "inf" if r["margin"] is None and r["capacity"] else (r["margin"] or "")
        rec = r["recommended"]["id"] if r["recommended"] else ""
        lines.append(f"| {r['joint']} | {r['spec_required_torque_nm']} | {r['envelope']['torque_nm']:.2f} | {rs} | "
                     f"{r['required_torque_nm']:.2f} | {r['actuator'] or ''} | {cap} | {m} | {r['status']} | {rec} |")
    for p in report["poses"]:
        if not p["valid"]:
            lines.append(f"\npose {p['name']}: not valid (limits {p['outside_limits']}, CoP inside {p.get('cop_inside')})")
    for w in report["warnings"]:
        lines.append(f"\nwarning: {w}")
    return "\n".join(lines)
