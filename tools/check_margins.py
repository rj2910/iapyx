#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# ///
"""Re-run the sizing for a robot and compare its margins with a recorded Daedalus report.

    uv run tools/check_margins.py                       # iapyx's own inputs and recorded report
    uv run tools/check_margins.py --root ../Daedalus    # Daedalus's inputs and recorded report, iapyx's engine

The engine is always this repo's `engine/sizing/`. `--root` only says where the inputs come from (robot spec,
catalog, overrides, pose set) and which recorded `engine/sizing/out/<robot>.sizing.json` to compare against, using
the paths the recorded report lists in `inputs`.

Fails (exit 1) when:
  * any joint fails, or a sized joint's margin is below the target (1.5x);
  * a joint, its actuator or its status differs from the recorded report;
  * a margin under 3x moved more than --tol from the recorded one (default 0.02);
  * an --expect JOINT=MARGIN is off by more than 0.0015 (default: knee_left=1.528 and knee_right=1.528, the tightest joints).
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
SIZE = HERE / "engine" / "sizing" / "size.py"
EXPECT_TOL = 0.0015


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="humanoid_streamlined")
    ap.add_argument("--root", type=Path, default=HERE, help="where the inputs and the recorded report live")
    ap.add_argument("--reference", type=Path, help="recorded report (default <root>/engine/sizing/out/<robot>.sizing.json)")
    ap.add_argument("--tol", type=float, default=0.02, help="largest allowed change of a margin")
    ap.add_argument("--expect", action="append", metavar="JOINT=MARGIN",
                    help="exact margin a joint must keep (repeatable; default knee_left=1.528 and knee_right=1.528)")
    ap.add_argument("--keep", type=Path, help="write the new report here too")
    a = ap.parse_args(argv)

    root = a.root.resolve()
    ref_path = a.reference or root / "engine" / "sizing" / "out" / f"{a.robot}.sizing.json"
    ref = json.loads(Path(ref_path).read_text())
    inp, st = ref["inputs"], ref["settings"]
    if inp.get("mjcf") or inp.get("inertials_from") or inp.get("trajectory") or inp.get("poses"):
        print("This check only re-runs static sizing with a pose set; the recorded report used more inputs.")
        return 2

    cmd = [sys.executable, str(SIZE), str(root / inp["spec"]), "--catalog", str(root / inp["catalog"])]
    if inp.get("overrides"):
        cmd += ["--overrides", str(root / inp["overrides"])]
    if inp.get("pose_set"):
        cmd += ["--pose-set", str(root / inp["pose_set"])]
    cmd += ["--basis", st["basis"], "--max-poses", str(st["max_poses"]), "--required", st["required_from"],
            "--steps", str(st["sweep_steps"]), "--cop-excursion", str(st["cop_excursion"])]
    if not st["sweep"]:
        cmd.append("--no-sweep")
    if not st["balance"]:
        cmd.append("--no-balance")

    with tempfile.TemporaryDirectory() as tmp:
        print("$", " ".join(Path(c).name if c.startswith("/") and c.endswith(".py") else c for c in cmd), flush=True)
        subprocess.run(cmd + ["--out", tmp], check=True, stdout=subprocess.DEVNULL)
        new = json.loads((Path(tmp) / f"{a.robot}.sizing.json").read_text())
    if a.keep:
        a.keep.write_text(json.dumps(new, indent=2) + "\n")

    errors: list[str] = []
    target = new["settings"]["torque_margin_target"]
    if new["summary"]["fail"]:
        errors.append(f"failing joints: {new['summary']['failing_joints']}")

    old_j = {j["joint"]: j for j in ref["joints"]}
    new_j = {j["joint"]: j for j in new["joints"]}
    if set(old_j) != set(new_j):
        errors.append(f"joint sets differ: only recorded {sorted(set(old_j) - set(new_j))}, "
                      f"only new {sorted(set(new_j) - set(old_j))}")

    print(f"\n{'joint':22} {'actuator':20} {'recorded':>9} {'now':>9} {'change':>8}")
    for name, n in new_j.items():
        o = old_j.get(name)
        if o is None:
            continue
        for key in ("actuator", "status"):
            if o.get(key) != n.get(key):
                errors.append(f"{name}: {key} {o.get(key)} -> {n.get(key)}")
        if n["margin"] is None or n["status"] not in ("pass", "fail"):
            continue
        if n["margin"] < target:
            errors.append(f"{name}: margin {n['margin']} below target {target}")
        d = None if o["margin"] is None else n["margin"] - o["margin"]
        flag = ""
        if d is not None and abs(d) > a.tol and min(o["margin"], n["margin"]) < 3:  # big margins may wander
            flag = "  <-- moved"
            errors.append(f"{name}: margin {o['margin']} -> {n['margin']} (more than {a.tol})")
        if n["margin"] < 3 or flag:
            print(f"{name:22} {str(n['actuator']):20} {o['margin']!s:>9} {n['margin']:>9} "
                  f"{'' if d is None else f'{d:+.3f}':>8}{flag}")

    for e in a.expect or ["knee_left=1.528", "knee_right=1.528"]:
        joint, want = e.split("=")
        got = new_j.get(joint, {}).get("margin")
        if got is None or abs(got - float(want)) > EXPECT_TOL:
            errors.append(f"{joint}: margin {got}, expected {want}")
        else:
            print(f"\n{joint}: {got}x (expected {want}x, target {target}x)")

    tight = min((j for j in new["joints"] if j["margin"] is not None and j["status"] == "pass"),
                key=lambda j: j["margin"])
    print(f"tightest: {tight['joint']} {tight['margin']}x · mass used {new['mass']['used_kg']} kg "
          f"(recorded {ref['mass']['used_kg']} kg) · {new['summary']['pass']} pass, {new['summary']['fail']} fail")

    if errors:
        print("\nFAIL\n  " + "\n  ".join(errors))
        return 1
    print("\nOK: every sized joint holds the target and matches the recorded margins.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
