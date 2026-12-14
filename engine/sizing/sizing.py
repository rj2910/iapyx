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
                origins: str = "world") -> Model:
    overrides = overrides or {}
    parts = {p["label"]: p for p in spec["parts"]}
    joints: dict[str, Joint] = {}
    child_joint: dict[str, Joint] = {}
    children: dict[str, list[Joint]] = {label: [] for label in parts}
    warnings: list[str] = []

    for j in spec.get("joints", []):
        lim = j.get("limits_deg")
        if lim is not None:
            lim = (math.radians(lim[0]), math.radians(lim[1])) if j["type"] == "revolute" else (lim[0] / 1000, lim[1] / 1000)
        jt = Joint(j["name"], j["type"], j["parent"], j["child"], unit(tuple(j["axis"])), mm(j["origin_mm"]),
                   lim, j.get("actuator"), j)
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
                warnings.append(f"part {label} has no mass (no printed.grams, actuator or override): counted as 0 kg")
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
    payload_kg = overrides.get("payload_kg", spec.get("requirements", {}).get("payload_kg", 0.0)) or 0.0
    if payload_kg > 0:
        for label, com in payload_points(model, spec, overrides):
            masses.append(Mass(label, payload_kg, com, "payload"))
    return model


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
    if spec.get("morphology") in ("biped", "humanoid"):
        root_com = next((m.com for m in model.masses if m.label == model.root), (0.0, 0.0, 0.0))
        return [(model.root, root_com)]
    depth = {label: len(model.ancestors_joints(label)) for label in model.children}
    parts = {p["label"]: p for p in spec["parts"]}
    leaves = [l for l in model.children if not model.children[l] and parts[l].get("layer") != "actuators"]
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
    From overrides {"feet": {label: {"size_mm": [L, W], "center_mm": [x, y]}}}; otherwise centred
    under the part's joint origin with L = 0.25 x height_mm and W = L / 2 (warned)."""
    f = (overrides or {}).get("feet", {}).get(label)
    origin = model.child_joint[label].origin if label in model.child_joint else (0.0, 0.0, 0.0)
    if f:
        L, W = f["size_mm"]
        c = mm(list(f["center_mm"]) + [0]) if "center_mm" in f else origin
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


# ---------------------------------------------------------------- sizing


def capacity(act: dict, basis: str) -> tuple[float, str]:
    if basis == "rated" and act.get("rated_torque_nm") is not None:
        return act["rated_torque_nm"], "rated"
    return act["peak_torque_nm"], "peak"


def suggest(catalog: dict[str, dict], required: float, target: float, basis: str,
            verified_only: bool = False) -> str | None:
    ok = []
    for a in catalog.values():
        if verified_only and not a.get("verified"):
            continue
        cap, _ = capacity(a, basis)
        if cap >= required * target:
            ok.append((a["mass_kg"], cap, a["id"]))
    return min(ok)[2] if ok else None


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


def default_stances(model: Model) -> list[str]:
    if model.spec.get("morphology") in ("biped", "humanoid"):
        feet = [p for p in model.children if p.startswith("foot")]
        if feet:
            return feet
    return [model.root]


def size(model: Model, catalog: dict[str, dict], poses: list[dict] | None = None,
         trajectory: dict | None = None, opts: Options | None = None,
         mujoco_torques: dict[str, float] | None = None) -> dict:
    """Run the sizing. Returns a report dict (see README for fields)."""
    opts = opts or Options()
    target = model.spec.get("requirements", {}).get("torque_margin_target", 1.5)
    stances = opts.stances or default_stances(model)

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
    for base, n in balanced.items():
        if opts.balance and base != model.root and n == 0:
            model.warnings.append(f"stance {base}: no evaluated pose keeps the CoM over the sole; its loads are not counted")
    bounds: dict[str, float] = {}
    for base in stances:
        for k, v in static_bound(model, base).items():
            bounds[k] = max(bounds.get(k, 0.0), v)

    rows = []
    for jt in model.joints.values():
        if jt.type == "fixed":
            continue
        w = worst.get(jt.name, {"value": 0.0, "pose": "zero", "stance": stances[0], "q_deg": {}})
        row = {"joint": jt.name, "type": jt.type, "actuator": jt.actuator,
               "demo_value_in_spec": jt.raw.get("required_torque_nm"),
               "worst_pose": w["pose"], "worst_q_deg": w["q_deg"], "stance": w["stance"]}
        if jt.type == "prismatic":
            row.update({"axial_force_n": round(w["value"], 3), "status": "not_sized",
                        "note": "prismatic: gravity load along the axis only; grip force and transmission are not modelled"})
            rows.append(row)
            continue
        req = w["value"]
        if mujoco_torques and jt.name in mujoco_torques:
            row["static_required_nm"] = round(req, 4)
            req = mujoco_torques[jt.name]
            row["method"] = "mujoco_inverse"
        else:
            row["method"] = "static_point_mass" + ("+inertia" if trajectory else "")
        row.update({"required_torque_nm": round(req, 4), "zero_pose_nm": round(zero.get(jt.name, 0.0), 4),
                    "bound_nm": round(bounds.get(jt.name, 0.0), 4)})
        if jt.actuator:
            act = catalog.get(jt.actuator)
            if act is None:
                raise ValueError(f"joint {jt.name}: unknown actuator {jt.actuator}")
            cap, used = capacity(act, opts.basis)
            margin = math.inf if req == 0 else cap / req
            row.update({"capacity_nm": cap, "capacity_basis": used,
                        "margin": None if margin == math.inf else round(margin, 3),
                        "status": "pass" if margin >= target else "fail"})
            if act.get("rated_torque_nm") is not None:
                row["peak_margin"] = None if req == 0 else round(act["peak_torque_nm"] / req, 3)
        else:
            row["status"] = "no_actuator"
        if req < 1e-9:
            row["note"] = "no gravity load in any pose (axis parallel to gravity?): size it from a trajectory or MuJoCo"
        row["suggestion"] = suggest(catalog, req, target, opts.basis, opts.verified_only)
        rows.append(row)

    return {
        "robot": model.spec["id"],
        "torque_margin_target": target,
        "basis": opts.basis,
        "stances": stances,
        "poses_evaluated": len(evaluated) * len(stances),
        "balanced_poses": balanced if opts.balance and any(b != model.root for b in stances) else None,
        "total_mass_kg": round(sum(m.kg for m in model.masses if m.what == "part"), 4),
        "payload": [{"part": m.label, "kg": m.kg, "at_mm": [round(c * 1000, 1) for c in m.com]}
                    for m in model.masses if m.what == "payload"],
        "warnings": model.warnings,
        "joints": rows,
    }


def sized_spec(spec: dict, report: dict) -> dict:
    """A copy of the spec with required_torque_nm filled in for revolute joints."""
    out = json.loads(json.dumps(spec))
    req = {r["joint"]: r["required_torque_nm"] for r in report["joints"] if "required_torque_nm" in r}
    for j in out.get("joints", []):
        if j["name"] in req:
            j["required_torque_nm"] = round(req[j["name"]], 3)
    return out


def markdown(report: dict) -> str:
    lines = [f"Sizing `{report['robot']}`: basis {report['basis']} torque, margin target "
             f"{report['torque_margin_target']}, {report['poses_evaluated']} poses, "
             f"{report['total_mass_kg']} kg of parts, stance {', '.join(report['stances'])}"
             + (f", balanced poses {report['balanced_poses']}" if report.get("balanced_poses") else ""),
             "",
             "| joint | spec demo | required N·m | zero pose | bound | actuator | capacity | margin | status | lightest passing |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for r in report["joints"]:
        if r["type"] == "prismatic":
            lines.append(f"| {r['joint']} | {r['demo_value_in_spec']} | {r['axial_force_n']} N axial | | | {r['actuator'] or ''} | | | not sized | |")
            continue
        lines.append(
            f"| {r['joint']} | {r['demo_value_in_spec']} | {r['required_torque_nm']:.3f} | {r['zero_pose_nm']:.3f} | "
            f"{r['bound_nm']:.3f} | {r['actuator'] or ''} | {r.get('capacity_nm', '')} {r.get('capacity_basis', '')} | "
            f"{'inf' if r.get('margin', '') is None else r.get('margin', '')} | {r['status']} | {r['suggestion'] or 'none'} |")
    for w in report["warnings"]:
        lines.append(f"\nwarning: {w}")
    return "\n".join(lines)
