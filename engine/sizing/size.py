# /// script
# requires-python = ">=3.10"
# dependencies = []
# ///
"""Size the actuators of a Daedalus robot spec.

    uv run engine/sizing/size.py spec/examples/arm.robot.json
    uv run engine/sizing/size.py spec.json --poses poses.json --trajectory traj.json
    uv run --with mujoco engine/sizing/size.py spec.json --mjcf robot.xml   # inverse dynamics (Wave 2)

Writes <out>/<id>.sized.robot.json (a copy of the spec with required_torque_nm filled in) and
<out>/<id>.sizing.json (the full report), and prints a table. Never edits the input spec.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sizing  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


def mujoco_torques(model: sizing.Model, mjcf: Path, poses: list[dict], trajectory: dict | None) -> dict[str, float]:
    """Max |joint torque| from MuJoCo inverse dynamics over the given poses / trajectory frames.
    MJCF joint names must equal the spec's joint names; hinge values in deg, slides in mm."""
    try:
        import mujoco
    except ImportError:
        sys.exit("--mjcf needs MuJoCo: run with `uv run --with mujoco engine/sizing/size.py ...`")
    m = mujoco.MjModel.from_xml_path(str(mjcf))
    d = mujoco.MjData(m)
    frames: list[tuple[dict, dict]] = [({}, {})]
    frames += [(sizing.deg_pose(model, p.get("q_deg", {})), {}) for p in poses]
    if trajectory:
        frames += sizing.trajectory_frames(model, trajectory)
    worst: dict[str, float] = {}
    names = [n for n, j in model.joints.items() if j.type != "fixed"]
    for q, qdd in frames:
        mujoco.mj_resetData(m, d)
        for n in names:
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
            if jid < 0:
                continue
            d.qpos[m.jnt_qposadr[jid]] = q.get(n, 0.0)
            d.qacc[m.jnt_dofadr[jid]] = qdd.get(n, 0.0)
        mujoco.mj_inverse(m, d)
        for n in names:
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
            if jid >= 0:
                worst[n] = max(worst.get(n, 0.0), abs(float(d.qfrc_inverse[m.jnt_dofadr[jid]])))
    return worst


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("spec", type=Path)
    ap.add_argument("--catalog", type=Path, default=ROOT / "actuators" / "catalog.json")
    ap.add_argument("--poses", type=Path, help='JSON: {"poses": [{"name": .., "q_deg": {joint: deg}}]}')
    ap.add_argument("--pose-set", type=Path, help='realistic contact poses: {"poses": [{"name", "contact": [feet], "q_deg", "balance": "auto"}]}; see poses/')
    ap.add_argument("--cop-excursion", type=float, help="single-support CoP shift, fraction of the half-sole (default: the pose set's cop_excursion, else 0)")
    ap.add_argument("--required", choices=["auto", "envelope", "realistic"], default="auto",
                    help="which result becomes required_torque_nm (auto: realistic when --pose-set is given)")
    ap.add_argument("--mass", choices=["auto", "parts"], default="auto",
                    help="auto: scale printed parts up to estimates.total_mass_kg when that is larger")
    ap.add_argument("--inertials-from", type=Path, help="take body masses and centres of mass from this MJCF (sim/<id>/<id>.xml)")
    ap.add_argument("--trajectory", type=Path, help='JSON: {"dt_s": .., "frames": [{joint: deg}, ...]}')
    ap.add_argument("--overrides", type=Path, help='JSON: {"parts": {label: {"mass_kg", "com_mm"}}, "payload_kg", "payload": {"part", "at_mm"}}')
    ap.add_argument("--origins", choices=["world", "relative"], default="world",
                    help="how to read joint origin_mm (default: robot frame at the zero pose, as the arm example)")
    ap.add_argument("--basis", choices=["rated", "peak"], default="rated",
                    help="actuator torque to check against (default rated: continuous holding)")
    ap.add_argument("--no-sweep", action="store_true", help="only the zero pose and given poses, no sweep over joint limits")
    ap.add_argument("--steps", type=int, default=7, help="samples per joint in the limit sweep")
    ap.add_argument("--stance", action="append", help="part fixed to the ground (repeatable); default root, or feet for legged robots")
    ap.add_argument("--no-balance", action="store_true", help="count stance poses even when the CoM is off the sole")
    ap.add_argument("--max-poses", type=int, default=20000, help="cap on swept poses (random sample above it)")
    ap.add_argument("--verified-only", action="store_true", help="suggest only verified catalog entries")
    ap.add_argument("--mjcf", type=Path, help="use MuJoCo inverse dynamics on this MJCF (needs --with mujoco)")
    ap.add_argument("--strict", action="store_true", help="exit 1 if any joint fails its margin")
    ap.add_argument("--out", type=Path, default=ROOT / "engine" / "sizing" / "out")
    a = ap.parse_args(argv)

    spec = json.loads(a.spec.read_text())
    catalog = sizing.load_catalog(a.catalog)
    overrides = json.loads(a.overrides.read_text()) if a.overrides else None
    model = sizing.build_model(spec, catalog, overrides, a.origins, a.mass)
    ps_doc = json.loads(a.pose_set.read_text()) if a.pose_set else {}
    pose_set = ps_doc.get("poses")
    if a.inertials_from:
        sizing.use_mjcf_inertials(model, a.inertials_from, scale_to_estimate=a.mass == "auto")
    cop_exc = a.cop_excursion if a.cop_excursion is not None else ps_doc.get("cop_excursion", 0.0)
    poses = json.loads(a.poses.read_text())["poses"] if a.poses else []
    traj = json.loads(a.trajectory.read_text()) if a.trajectory else None
    mj = None
    if a.mjcf:
        mj = mujoco_torques(model, a.mjcf, poses, traj)
    opts = sizing.Options(basis=a.basis, sweep=not a.no_sweep, steps=a.steps, stances=a.stance,
                          verified_only=a.verified_only, balance=not a.no_balance,
                          max_poses=a.max_poses, overrides=overrides, required_from=a.required,
                          cop_excursion=cop_exc)

    def rel(p):
        if p is None:
            return None
        p = Path(p).resolve()
        return str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else p.name
    inputs = {"spec": rel(a.spec), "catalog": rel(a.catalog), "overrides": rel(a.overrides),
              "pose_set": rel(a.pose_set), "poses": rel(a.poses), "trajectory": rel(a.trajectory), "mjcf": rel(a.mjcf), "inertials_from": rel(a.inertials_from)}
    report = sizing.size(model, catalog, poses, traj, opts, mj, pose_set, inputs)

    out = a.out.resolve()
    if out.is_relative_to(ROOT / "spec") or out.is_relative_to(ROOT / "actuators"):
        sys.exit("refusing to write into spec/ or actuators/: those are contract files")
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{spec['id']}.sized.robot.json").write_text(json.dumps(sizing.sized_spec(spec, report), indent=2) + "\n")
    (out / f"{spec['id']}.sizing.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
    print(sizing.markdown(report))
    print(f"\nwrote {out / (spec['id'] + '.sized.robot.json')} and {spec['id']}.sizing.json")
    return 1 if a.strict and any(r.get("status") == "fail" for r in report["joints"]) else 0


if __name__ == "__main__":
    sys.exit(main())
