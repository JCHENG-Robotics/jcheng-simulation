#!/usr/bin/env python3
"""Check and freeze a standard KIC G2 evidence bundle offline."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_observation_admission import (  # noqa: E402
    DIGEST, assess_bundle, parse_evidence_json,
)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("--expect-freeze", help="SHA-256 from the prior accepted intake")
    args = parser.parse_args()
    if args.expect_freeze is not None and not DIGEST.fullmatch(args.expect_freeze):
        parser.error("--expect-freeze requires sha256:<64 lowercase hexadecimal digits>")
    try:
        bundle = parse_evidence_json(args.bundle.read_text(encoding="utf-8"))
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    result = assess_bundle(bundle, args.bundle.parent, args.expect_freeze)
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0 if result["intake_status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
