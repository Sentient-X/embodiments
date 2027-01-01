#!/usr/bin/env python3
"""Re-key dynamics documents identified against one description to a re-rendered one.

A dynamics calibration (and every document that records the description it was identified
against: plans, sweeps, the parity fixture) names its description by ``description_sha256``,
and ``Dynamics::calibrated`` refuses one whose digest is not the description's. The documents
move to the new digest when the re-render reaches nothing they identify, which
``sx_embodiments.redescription`` decides, and each joint's ``velocity`` and ``effort`` limits are
still finite positive numbers. A station applies the same rule (``Dynamics::superseding``), so a
calibration keyed to an earlier description the package keeps (``_by_digest``) needs no re-key;
this tool moves the repository's own documents.

Anything else is refused, and the calibration must be identified again.

Run from the package root:
``python tools/rekey_dynamics.py --old <old.urdf> --new <new.urdf> <document.json>...``.
The old description comes from git (``git show <commit>:assets/.../robot.urdf > old.urdf``).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from sx_embodiments.redescription import RATES, check_reaches_none, without_unread
from sx_embodiments.redescription import RedescriptionError as RekeyError


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _limits_are_numbers(path: Path) -> None:
    for limit in ET.parse(path).getroot().iter("limit"):
        for name in RATES:
            text = limit.get(name)
            if text is None:
                raise RekeyError(f"{path}: a <limit> has no {name}")
            try:
                value = float(text)
            except ValueError:
                raise RekeyError(f"{path}: <limit {name}={text!r}> is not a number") from None
            if not (math.isfinite(value) and value > 0.0):
                raise RekeyError(f"{path}: <limit {name}={text!r}> is not finite and positive")


def _identified(node: object) -> tuple[set[str], set[str]]:
    """The links and joints every calibration in a document identifies, however deep."""
    links: set[str] = set()
    joints: set[str] = set()
    if isinstance(node, dict):
        for key, field in (("links", "link"), ("joints", "joint")):
            value = node.get(key)
            if isinstance(value, list):
                # A calibration's entries name theirs; a plan lists the joints it excites.
                named = {
                    str(item[field]) if isinstance(item, dict) else item
                    for item in value
                    if (isinstance(item, dict) and field in item) or isinstance(item, str)
                }
                (links if key == "links" else joints).update(named)
        for value in node.values():
            more_links, more_joints = _identified(value)
            links |= more_links
            joints |= more_joints
    elif isinstance(node, list):
        for item in node:
            more_links, more_joints = _identified(item)
            links |= more_links
            joints |= more_joints
    return links, joints


def check_rekeyable(old: Path, new: Path, identified: tuple[set[str], set[str]]) -> None:
    """Refuse two descriptions whose difference reaches an identified link or joint
    (``sx_embodiments.redescription``), and a new one whose velocity or effort limits are not
    finite positive numbers."""
    _limits_are_numbers(new)
    links, joints = identified
    check_reaches_none(old.read_bytes(), new.read_bytes(), links=links, joints=joints)


def check_only_velocity(old: Path, new: Path) -> None:
    """Refuse two descriptions that differ in anything but unread ``<limit>`` attributes
    (``redescription.UNREAD``), and a new one whose velocity or effort is not a finite positive
    number."""
    _limits_are_numbers(new)
    if without_unread(old.read_bytes()) != without_unread(new.read_bytes()):
        raise RekeyError(f"{new} differs from {old} beyond joint limits: identify again")


def _recorded(node: object) -> list[object]:
    """Every ``description_sha256`` in a document, however deep (a fixture nests one)."""
    if isinstance(node, dict):
        found: list[object] = [v for k, v in node.items() if k == "description_sha256"]
        for value in node.values():
            found += _recorded(value)
        return found
    if isinstance(node, list):
        return [found for item in node for found in _recorded(item)]
    return []


def rekey(document: Path, old_sha: str, new_sha: str, *, write: bool = True) -> bool:
    """Move every ``description_sha256`` in ``document`` from ``old_sha`` to ``new_sha``;
    returns whether it changed."""
    text = document.read_text(encoding="utf-8")
    recorded = _recorded(json.loads(text))
    if not recorded:
        raise RekeyError(f"{document} names no description")
    if all(value == new_sha for value in recorded):
        return False
    if any(value != old_sha for value in recorded):
        raise RekeyError(
            f"{document} names descriptions {sorted(set(map(str, recorded)))}, not {old_sha}"
        )
    # Any JSON spacing: a station writes its calibrations compact.
    field = re.compile(rf'("description_sha256"\s*:\s*")({old_sha})(")')
    new, count = field.subn(rf"\g<1>{new_sha}\g<3>", text)
    if count != len(recorded):
        raise RekeyError(f"{document} does not carry each digest as a plain string field")
    if write:
        document.write_text(new, encoding="utf-8")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--old", type=Path, required=True, help="the description identified against"
    )
    parser.add_argument("--new", type=Path, required=True, help="the re-rendered description")
    parser.add_argument("documents", type=Path, nargs="+")
    arguments = parser.parse_args()
    try:
        identified: tuple[set[str], set[str]] = (set(), set())
        for document in arguments.documents:
            links, joints = _identified(json.loads(document.read_text(encoding="utf-8")))
            identified = (identified[0] | links, identified[1] | joints)
        check_rekeyable(arguments.old, arguments.new, identified)
        old_sha, new_sha = digest(arguments.old), digest(arguments.new)
        # Every document is checked before any is written: one refused leaves all as they were.
        for document in arguments.documents:
            rekey(document, old_sha, new_sha, write=False)
        for document in arguments.documents:
            moved = rekey(document, old_sha, new_sha)
            sys.stdout.write(f"{'re-keyed' if moved else 'already current'}: {document}\n")
    except (RekeyError, json.JSONDecodeError, OSError, UnicodeDecodeError, ET.ParseError) as error:
        sys.stderr.write(f"rekey_dynamics: {error}\n")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
