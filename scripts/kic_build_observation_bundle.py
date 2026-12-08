#!/usr/bin/env python3
"""Build a standard KIC G2 bundle from hashed, aligned exports offline."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_observation_admission import assess_bundle, parse_evidence_json  # noqa: E402
from jcheng_simulation_robots.kic_observation_bundle import assemble_bundle  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("selection", type=Path)
    args = parser.parse_args()
    try:
        selection = parse_evidence_json(args.selection.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    root = args.selection.parent
    try:
        bundle = assemble_bundle(selection, root)
    except ValueError as exc:
        print(f"BLOCKED: {exc}", file=sys.stderr)
        return 1
    report = assess_bundle(bundle, root)
    if report["intake_status"] != "PASS":
        print(json.dumps(report, indent=2, sort_keys=True), file=sys.stderr)
        return 1
    print(json.dumps(bundle, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
