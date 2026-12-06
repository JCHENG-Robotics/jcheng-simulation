"""Headless smoke test for the offline execution ladder.

Examples::

    python3 -m jcheng_simulation_robots.offline.smoke --backend kinematic
    python3 -m jcheng_simulation_robots.offline.smoke --backend mock --seeds 10
    python3 -m jcheng_simulation_robots.offline.smoke --backend replay \
        --replay tests/fixtures/offline/replay_armpi.jsonl

Exit codes: 0 all runs succeeded, 1 at least one task failure, 2 input error.
No ROS, no DDS and no device is used.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

from ..profile import Profile, load_profile
from .backends import build_backend
from .kinematics import load_chain
from .perturb import PerturbationConfig
from .runner import load_replay_samples, run_and_record, sweep, write_record
from .scene import default_cell_scene, load_scene

ROOT = Path(__file__).resolve().parents[5]
DEFAULT_PROFILE = ROOT / "ros2_ws" / "src" / "jcheng_simulation_robots" / "robots" / "armpi_ultra" / "robot.yaml"


def _profile(path: Path) -> Profile:
    profile = load_profile(path)
    if profile.urdf is None or not profile.urdf.exists():
        raise SystemExit(f"profile has no URDF: {profile.robot_id}")
    return profile


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="jcheng-sim-smoke", description=__doc__)
    parser.add_argument("--backend", choices=("mock", "kinematic", "replay"), default="kinematic")
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE)
    parser.add_argument("--scene", type=Path, default=None)
    parser.add_argument("--replay", type=Path, default=None, help="JSONL replay samples")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--seeds", type=int, default=0, help="run seeds 0..N-1 instead of one run")
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--object-xy-m", type=float, default=0.010)
    parser.add_argument("--occlusion", type=float, default=0.0)
    parser.add_argument("--latency-steps", type=int, default=0)
    args = parser.parse_args(argv)

    try:
        profile = _profile(args.profile)
        scene = load_scene(args.scene) if args.scene else default_cell_scene()
        chain = load_chain(profile.urdf)
        config = PerturbationConfig(
            object_xy_m=args.object_xy_m,
            occlusion_probability=args.occlusion,
            command_latency_steps=args.latency_steps,
            seed=args.seed,
        )
        replay = load_replay_samples(args.replay) if args.replay else None
    except Exception as exc:  # input errors are exit 2, not a silent traceback
        print(f"input error: {exc}", file=sys.stderr)
        return 2

    def factory(seed: int):
        return build_backend(
            args.backend,
            profile,
            chain,
            seed=seed,
            replay_samples=replay,
            replay_joint_names=profile.joint_names if replay is not None else None,
            replay_source_class="synthetic" if replay is not None else "recorded",
            occlusion_probability=config.occlusion_probability,
            observation_noise_rad=config.observation_noise_rad,
            command_latency_steps=config.command_latency_steps,
        )

    if args.seeds:
        report = sweep(
            backend_factory=factory,
            scene=scene,
            profile=profile,
            chain=chain,
            config=config,
            seeds=list(range(args.seeds)),
        )
        report["backend"] = args.backend
        report["scene_hash"] = scene.scene_hash
        print(json.dumps(report, indent=2, sort_keys=True))
        if args.out:
            write_record(report, args.out)
        return 0 if report["successes"] == report["count"] else 1

    record = run_and_record(
        backend=factory(args.seed),
        scene=scene,
        profile=profile,
        chain=chain,
        config=config,
        seed=args.seed,
    )
    print(json.dumps({"run_id": record["run_id"], "result": record["result"]}, indent=2, sort_keys=True))
    if args.out:
        write_record(record, args.out)
        print(f"wrote {args.out}", file=sys.stderr)
    return 0 if record["result"]["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
