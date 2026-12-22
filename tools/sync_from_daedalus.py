#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# ///
"""Copy iapyx's files from a Daedalus commit, then rewrite PROVENANCE.json.

Until Daedalus consumes iapyx, the sizing engine and the catalog are still edited in Daedalus. This script brings
those edits over unchanged: every path in SYNCED is replaced by Daedalus's version at REV (files Daedalus deleted
are deleted here too). Nothing outside SYNCED is touched: README.md, LICENSE, tools/, .github/ and PROVENANCE.json
belong to iapyx. Git-ignored files (actuators/step/) are left alone.

Usage:  uv run tools/sync_from_daedalus.py /path/to/Daedalus [REV]
        REV defaults to claude/streamlined-strength-pages-256158, the branch the portal deploys.

Then:   git diff --stat && uv run tools/check_margins.py
If the sizing poses or masses changed in Daedalus, the recorded report changes with them and the check compares
against the new record. Pass --expect knee_left=<new margin> if the knee moved on purpose.
"""
from __future__ import annotations

import io
import json
import subprocess
import sys
import tarfile
from datetime import date
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
PROVENANCE = HERE / "PROVENANCE.json"
DEFAULT_REV = "claude/streamlined-strength-pages-256158"

# Same paths in both repos. Directories end in "/".
SYNCED = [
    "engine/sizing/",
    "engine/ankle/",
    "actuators/",
    "spec/examples/arm.robot.json",
    "spec/examples/humanoid_streamlined.robot.json",
    "docs/progress/wave1-actuators.md",
]
ROBOT = "humanoid_streamlined"


def git(repo: Path | str, *args: str) -> bytes:
    return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True).stdout


def resolve(repo: str, rev: str) -> str:
    for cand in (rev, f"origin/{rev}", f"fork/{rev}"):
        try:
            return git(repo, "rev-parse", "--verify", "-q", f"{cand}^{{commit}}").decode().strip()
        except subprocess.CalledProcessError:
            continue
    raise SystemExit(f"{rev}: not found in {repo} (fetch it first)")


def main(argv: list[str]) -> int:
    if not argv:
        print(__doc__)
        return 2
    repo = argv[0]
    commit = resolve(repo, argv[1] if len(argv) > 1 else DEFAULT_REV)

    # Remove iapyx's tracked copies, then extract Daedalus's.
    tracked = git(HERE, "ls-files", "-z", "--", *SYNCED).decode().split("\0")
    for f in filter(None, tracked):
        (HERE / f).unlink(missing_ok=True)
    tar = tarfile.open(fileobj=io.BytesIO(git(repo, "archive", commit, "--", *SYNCED)))
    n = 0
    for m in tar.getmembers():
        if m.isfile():
            dest = HERE / m.name
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(tar.extractfile(m).read())
            n += 1

    last = git(repo, "log", "-1", "--format=%H%x09%ad%x09%s", "--date=short", commit, "--",
               *SYNCED).decode().strip().split("\t")
    report = json.loads((HERE / "engine/sizing/out" / f"{ROBOT}.sizing.json").read_text())
    margins = {j["joint"]: j["margin"] for j in report["joints"] if j["margin"] is not None}
    prov = {
        "source_repo": "https://github.com/rj2910/Daedalus",
        "source_branch": DEFAULT_REV if len(argv) < 2 else argv[1],
        "source_commit": commit,
        "source_commit_date": git(repo, "log", "-1", "--format=%ad", "--date=iso-strict", commit).decode().strip(),
        "last_commit_touching_synced_paths": {"sha": last[0], "date": last[1], "subject": last[2]},
        "synced_on": date.today().isoformat(),
        "paths": SYNCED,
        "files": n,
        "rewrites": [],
        "recorded_sizing": {
            "robot": ROBOT,
            "report": f"engine/sizing/out/{ROBOT}.sizing.json",
            "mass_used_kg": report["mass"]["used_kg"],
            "knee_left_margin": margins.get("knee_left"),
            "knee_right_margin": margins.get("knee_right"),
            "target": report["settings"]["torque_margin_target"],
        },
        "notes": [
            "engine/ankle/rsu.py is here because engine/sizing/sizing.py imports it; theseus owns the runtime copy.",
            "spec/examples/*.robot.json are inputs owned by Daedalus (schema in minos); iapyx never edits them.",
        ],
    }
    PROVENANCE.write_text(json.dumps(prov, indent=2) + "\n")
    print(f"Synced {n} files from Daedalus {commit[:10]}. Now: git diff --stat && uv run tools/check_margins.py")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
