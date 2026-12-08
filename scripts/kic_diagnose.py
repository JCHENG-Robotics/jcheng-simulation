#!/usr/bin/env python3
"""KIC-20261208-G1.2: standard read-only kinematic diagnostic CLI.

No Agent or LLM is required.  The CLI consumes existing KIC evidence JSON and
emits a JSON and/or Markdown report.  It never applies a calibration or talks
to a robot.

Usage:
    PYTHONPATH=ros2_ws/src/jcheng_simulation_robots \
      python3 scripts/kic_diagnose.py \
      --dataset-audit /path/to/1127-20.audit.json \
      --reference-fk /path/to/reference_fk.json \
      --uncertainty /path/to/uncertainty.json \
      --mujoco /path/to/mujoco_consistency.json \
      --out-json /tmp/kic-diagnostic.json \
      --out-md /tmp/kic-diagnostic.md
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_diagnostics import (  # noqa: E402
    build_diagnostic_report,
    render_markdown,
)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset-audit", required=True)
    parser.add_argument("--reference-fk", required=True)
    parser.add_argument("--uncertainty")
    parser.add_argument("--mujoco")
    parser.add_argument("--gazebo")
    parser.add_argument("--out-json")
    parser.add_argument("--out-md")
    args = parser.parse_args()
    report = build_diagnostic_report(
        dataset_audit=args.dataset_audit,
        reference_fk=args.reference_fk,
        uncertainty=args.uncertainty,
        mujoco=args.mujoco,
        gazebo=args.gazebo,
    )
    if args.out_json:
        out = Path(args.out_json)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        print(out)
    if args.out_md:
        out = Path(args.out_md)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(render_markdown(report), encoding="utf-8")
        print(out)
    if not args.out_json and not args.out_md:
        print(json.dumps(report, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
