"""Mint BAM's identified motors and its own friction numbers from a clone of Rhoban's repository.

- ``sx_embodiments/bam-identified.json``: every ``bam/params/<motor>/m*.json`` as upstream
  wrote it. ``sx_embodiments.bam`` reads it.
- ``drivers/sx-embodiment-drivers/tests/fixtures/bam-parity.json``: what upstream's
  ``Model.compute_frictions`` returns for each of those files over a fixed grid of drive torque,
  load torque and speed. ``sx_embodiments.friction.BamFriction`` and
  ``sx_embodiment_drivers::JointFriction`` are held to it.

The clone is imported, so run this isolated and from another directory; nothing here needs
sx-embodiments installed:

    uv run --no-project --isolated --with numpy --with colorama \
        python -I <this repository>/tools/mint_bam_parity.py <clone of github.com/Rhoban/bam>
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "sx_embodiments/bam-identified.json"
FIXTURE = ROOT / "drivers/sx-embodiment-drivers/tests/fixtures/bam-parity.json"

#: Together, opposed, equal, equal and opposed, and each alone; moving, still and creeping.
MOTOR = (-1.5, -0.3, 0.0, 0.3, 1.5)
EXTERNAL = (-1.5, -0.6, 0.0, 0.6, 1.5)
VELOCITY = (-1.5, 0.0, 0.05)


def git(clone: Path, *arguments: str) -> str:
    return subprocess.run(
        ["git", "-c", "core.fsmonitor=false", "-C", str(clone), *arguments],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()


def main(clone: Path) -> None:
    commit = git(clone, "rev-parse", "HEAD")
    if git(clone, "status", "--porcelain", "--", "bam"):
        raise SystemExit("the clone's bam/ is not the commit it is at")
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(clone))
    # The clone's, on the path only from here.
    from bam.model import load_model_from_dict  # pyright: ignore[reportMissingImports]

    root = clone / "bam/params"
    files = {
        path.relative_to(root).as_posix(): json.loads(path.read_text())
        for path in sorted(root.glob("*/m*.json"))
    }
    source = {"repository": "https://github.com/Rhoban/bam", "commit": commit}
    DATA.write_text(
        json.dumps({**source, "license": "Apache-2.0", "files": files}, indent=1) + "\n"
    )

    grid = [(m, e, v) for m in MOTOR for e in EXTERNAL for v in VELOCITY]
    cases: dict[str, dict[str, object]] = {}
    for name, parameters in files.items():
        model = load_model_from_dict(parameters)
        found = [model.compute_frictions(*point) for point in grid]
        (damping,) = {float(damping) for _, damping in found}
        cases[name] = {"budget": [float(budget) for budget, _ in found], "damping": damping}
    head = {**source, "grid_is": ["motor torque", "external torque", "velocity"], "grid": grid}
    lines = ",\n".join(f"  {json.dumps(name)}: {json.dumps(case)}" for name, case in cases.items())
    FIXTURE.write_text(f'{json.dumps(head)[:-1]}, "cases": {{\n{lines}\n}}}}\n')
    print(f"{commit}: {len(files)} files, {len(grid)} points each")


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
