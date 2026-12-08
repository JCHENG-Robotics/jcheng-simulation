#!/usr/bin/env python3
"""Check and freeze a standard KIC G2 evidence bundle offline."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots"))

from jcheng_simulation_robots.kic_observation_admission import DIGEST, assess_bundle  # noqa: E402


def _unique_keys(pairs: list[tuple[str, object]]) -> dict[str, object]:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def _finite_float(text: str) -> float:
    value = float(text)
    if not math.isfinite(value):
        raise ValueError("JSON numbers must be finite")
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("--expect-freeze", help="SHA-256 from the prior accepted intake")
    args = parser.parse_args()
    if args.expect_freeze is not None and not DIGEST.fullmatch(args.expect_freeze):
        parser.error("--expect-freeze requires sha256:<64 lowercase hexadecimal digits>")
    try:
        bundle = json.loads(
            args.bundle.read_text(encoding="utf-8"), object_pairs_hook=_unique_keys,
            parse_float=_finite_float, parse_constant=_finite_float,
        )
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    result = assess_bundle(bundle, args.bundle.parent, args.expect_freeze)
    print(json.dumps(result, indent=2, sort_keys=True))
    return 0 if result["intake_status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
