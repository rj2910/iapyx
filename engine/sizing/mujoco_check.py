# /// script
# requires-python = ">=3.10"
# dependencies = ["mujoco>=3.1", "numpy"]
# ///
"""Cross-check the static sizing engine against MuJoCo on the same poses.

    uv run engine/sizing/mujoco_check.py spec/examples/arm.robot.json sim/arm/arm.xml
    uv run engine/sizing/mujoco_check.py <biped.robot.json> sim/biped/biped.xml \\
        --overrides engine/sizing/examples/biped-rev.overrides.json --pose-set engine/sizing/poses/biped.realistic.json

Fixed base (no freejoint): gravity torques from mj_inverse at zero velocity and acceleration over the
zero pose and a seeded sample of poses within the joint limits, against the engine's joint_loads.

Floating base (freejoint): every pose of the pose set. MuJoCo's own centre of mass sets the ground
forces with the engine's rule (double support split by moment balance, single support CoP under the
CoM or shifted by the pose's cop_offset_mm with the inverted-pendulum horizontal force). They are
applied at the CoP through the foot Jacobian, and the joint torque is qfrc_inverse - J^T F.

Both sides use the same masses (run with --mass parts: the MJCF has no estimate scaling and no
payload, so the payload is set to 0). The difference is the engine's point-mass, link-midpoint centre
of mass against the CAD inertials.
"""
from __future__ import annotations

import argparse
import json
import math
import random
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sizing  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
G = sizing.G


def joint_ids(m, names):
    out = {}
    for n in names:
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
        if jid >= 0:
            out[n] = jid
    return out


def set_pose(m, d, jids, q):
    d.qpos[:] = m.qpos0
    d.qvel[:] = 0
    d.qacc[:] = 0
    for n, jid in jids.items():
        d.qpos[m.jnt_qposadr[jid]] = q.get(n, 0.0)
    mujoco.mj_forward(m, d)  # positions, CoM, Jacobians; it also overwrites qacc ...
    d.qacc[:] = 0  # ... so zero it again: static inverse dynamics


def gravity_torques(m, d, jids, q):
    set_pose(m, d, jids, q)
    mujoco.mj_inverse(m, d)
    return {n: float(d.qfrc_inverse[m.jnt_dofadr[jid]]) for n, jid in jids.items()}


def contact_torques(m, d, jids, q, feet, soles_local, cop_offset=None):
    """Joint torques for a contact pose with ground forces from MuJoCo's own CoM."""
    set_pose(m, d, jids, q)
    mujoco.mj_inverse(m, d)
    W = float(np.sum(m.body_mass)) * G
    root = 1  # first body under the world
    com = d.subtree_com[root].copy()
    bids = {f: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f) for f in feet}
    centres = {f: d.xpos[bids[f]] + d.xmat[bids[f]].reshape(3, 3) @ soles_local[f] for f in feet}
    forces = {}
    if len(feet) == 1:
        f = feet[0]
        p = np.array([com[0], com[1], centres[f][2]])
        Fh = np.zeros(2)
        if cop_offset is not None:
            p = centres[f] + np.array([cop_offset[0], cop_offset[1], 0.0])
            zc = com[2] - p[2]
            Fh = W * (com[:2] - p[:2]) / zc
        forces[f] = (p, np.array([Fh[0], Fh[1], W]))
    else:
        f1, f2 = feet
        c1, c2 = centres[f1], centres[f2]
        dv = (c1 - c2)[:2]
        t = 0.5 if not dv.any() else float(np.clip(np.dot(com[:2] - c2[:2], dv) / np.dot(dv, dv), 0, 1))
        shift = np.append(com[:2] - (t * c1 + (1 - t) * c2)[:2], 0.0)
        forces[f1] = (c1 + shift, np.array([0, 0, t * W]))
        forces[f2] = (c2 + shift, np.array([0, 0, (1 - t) * W]))
    qext = np.zeros(m.nv)
    jacp = np.zeros((3, m.nv))
    for f, (p, F) in forces.items():
        mujoco.mj_jac(m, d, jacp, None, p, bids[f])
        qext += jacp.T @ F
    tau = d.qfrc_inverse - qext
    return {n: float(tau[m.jnt_dofadr[jid]]) for n, jid in jids.items()}, com


def sole_local(m, d, foot, fp):
    """Sole centre (spec frame, built pose, z = 0) in the foot body's frame."""
    d.qpos[:] = m.qpos0
    mujoco.mj_forward(m, d)
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, foot)
    R = d.xmat[b].reshape(3, 3)
    return R.T @ (np.array([fp[0], fp[1], 0.0]) - d.xpos[b])


def summarise(rows_eng, rows_mj, names):
    out = []
    for n in names:
        e = np.array([r[n] for r in rows_eng])
        mj = np.array([r[n] for r in rows_mj])
        emax, mmax = float(np.max(np.abs(e))), float(np.max(np.abs(mj)))
        diff = np.abs(np.abs(e) - np.abs(mj))
        out.append({"joint": n, "engine_max_nm": round(emax, 4), "mujoco_max_nm": round(mmax, 4),
                    "max_diff_pct": None if mmax < 1e-6 else round(100 * (emax - mmax) / mmax, 2),
                    "worst_pose_abs_diff_nm": round(float(np.max(diff)), 4),
                    "rms_diff_nm": round(float(np.sqrt(np.mean(diff ** 2))), 4)})
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("spec", type=Path)
    ap.add_argument("mjcf", type=Path)
    ap.add_argument("--catalog", type=Path, default=ROOT / "actuators" / "catalog.json")
    ap.add_argument("--overrides", type=Path)
    ap.add_argument("--pose-set", type=Path)
    ap.add_argument("--engine-inertials", action="store_true", help="give the engine the MJCF's masses and centres of mass (should then match)")
    ap.add_argument("--source", default="", help="free text recorded in the report, e.g. the branch and commit of the MJCF")
    ap.add_argument("--samples", type=int, default=2000, help="random poses for fixed-base robots")
    ap.add_argument("--out", type=Path, default=ROOT / "engine" / "sizing" / "out")
    a = ap.parse_args(argv)

    spec = json.loads(a.spec.read_text())
    cat = sizing.load_catalog(a.catalog)
    ov = json.loads(a.overrides.read_text()) if a.overrides else {}
    ov = {**ov, "payload_kg": 0.0}
    model = sizing.build_model(spec, cat, ov, mass_source="parts")
    if a.engine_inertials:
        sizing.use_mjcf_inertials(model, a.mjcf, scale_to_estimate=False)
    m = mujoco.MjModel.from_xml_path(str(a.mjcf))
    # contacts, limits and equality couplings are not part of the static model: switch them off so
    # random poses with self-collisions do not add constraint forces to qfrc_inverse
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONSTRAINT
    d = mujoco.MjData(m)
    names = [n for n, j in model.joints.items() if j.type == "revolute"]
    jids = joint_ids(m, [n for n, j in model.joints.items() if j.type != "fixed"])
    missing = [n for n in names if n not in jids]
    floating = any(m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE for i in range(m.njnt))
    import hashlib
    report = {"robot": spec["id"], "source": a.source, "engine_inertials": "mjcf" if a.engine_inertials else "spec point masses",
              "spec_sha256": hashlib.sha256(a.spec.read_bytes()).hexdigest()[:16],
              "mjcf_file": a.mjcf.name, "mjcf_sha256": hashlib.sha256(a.mjcf.read_bytes()).hexdigest()[:16],
              "mjcf_mass_kg": round(float(np.sum(m.body_mass)), 4),
              "engine_mass_kg": round(sum(x.kg for x in model.masses), 4),
              "floating_base": floating, "missing_in_mjcf": missing}
    names = [n for n in names if n in jids]
    rows_e, rows_m, labels = [], [], []

    if not floating:
        rng = random.Random(0)
        poses = [{}]
        for _ in range(a.samples):
            poses.append({n: rng.uniform(*model.joints[n].limits) for n in names if model.joints[n].limits})
        for q in poses:
            le = sizing.joint_loads(model, q)
            rows_e.append({n: le[n]["torque_nm"] for n in names})
            rows_m.append(gravity_torques(m, d, jids, q))
        report["poses"] = len(poses)
    else:
        if not a.pose_set:
            sys.exit("floating-base robots need --pose-set")
        ps = json.loads(a.pose_set.read_text())
        feet = sorted({f for p in ps["poses"] for f in p.get("contact", [])})
        soles = {f: sizing.footprint(model, f, ov) for f in feet}
        sl = {f: sole_local(m, d, f, soles[f]) for f in feet}
        res = sizing.run_pose_set(model, ps["poses"], soles, ps.get("cop_excursion", 0.0))
        com_gap = []
        for r in res:
            if not r["valid"] or not r["contact"]:
                continue
            q = r["q"]
            off = None
            if "cop_offset_mm" in r:
                off = (r["cop_offset_mm"][0] / 1000, r["cop_offset_mm"][1] / 1000)
            tmj, com = contact_torques(m, d, jids, q, r["contact"], sl, off)
            rows_e.append({n: r["loads"][n]["torque_nm"] for n in names})
            rows_m.append(tmj)
            labels.append(r["name"])
            ce = sizing.centre_of_mass(model, sizing.forward(model, q))
            com_gap.append(float(np.linalg.norm(np.array(ce) - com)))
        report["poses"] = len(labels)
        report["com_gap_mm"] = {"max": round(1000 * max(com_gap), 2), "mean": round(1000 * sum(com_gap) / len(com_gap), 2)}
    report["joints"] = summarise(rows_e, rows_m, names)
    if labels:
        worst = {}
        for n in names:
            k = max(range(len(labels)), key=lambda i: abs(rows_m[i][n]))
            worst[n] = {"pose": labels[k], "mujoco_nm": round(abs(rows_m[k][n]), 4), "engine_nm": round(abs(rows_e[k][n]), 4)}
        report["mujoco_worst_pose"] = worst

    a.out.mkdir(parents=True, exist_ok=True)
    suffix = ".mjcf-inertials" if a.engine_inertials else ""
    (a.out / f"{spec['id']}.mujoco_check{suffix}.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"{spec['id']}: {report['poses']} poses, mass engine {report['engine_mass_kg']} kg / MJCF {report['mjcf_mass_kg']} kg"
          + (f", CoM gap max {report['com_gap_mm']['max']} mm" if "com_gap_mm" in report else ""))
    print("| joint | engine max N·m | MuJoCo max N·m | diff % | worst-pose |Δ| N·m | RMS |Δ| N·m |")
    print("|---|---|---|---|---|---|")
    for r in report["joints"]:
        print(f"| {r['joint']} | {r['engine_max_nm']:.3f} | {r['mujoco_max_nm']:.3f} | {r['max_diff_pct']} | "
              f"{r['worst_pose_abs_diff_nm']:.3f} | {r['rms_diff_nm']:.3f} |")
    if missing:
        print("joints missing in the MJCF:", missing)


if __name__ == "__main__":
    main()
