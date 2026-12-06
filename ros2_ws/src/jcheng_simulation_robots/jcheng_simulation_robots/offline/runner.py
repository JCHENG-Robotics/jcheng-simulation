"""Execution records for the offline ladder.

A record is a JSON document with an input-derived ``run_id``. Wall-clock time is
recorded only as ``generated_at`` and is excluded from the id, so the same
scene, perturbation, backend and seed produce the same id on any host.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Sequence

from ..profile import Profile
from .backends import OfflineBackend
from .kinematics import Chain, chain_summary
from .perturb import PerturbationConfig, SampledPerturbation, sample
from .scene import CellScene
from .task import TaskResult, run_cell_task, task_config_hash

RECORD_SCHEMA = "jcheng.simulation.execution_record.v1"

_LIMITATIONS = {
    "mock": (
        "L0 only: first-order joint model, no contact, no sensor physics, no servo "
        "tracking. Passing does not validate the task on Gazebo or hardware."
    ),
    "kinematic": (
        "L1 only: exact joint targets and URDF FK, no dynamics, contact, compliance "
        "or calibration. Passing does not validate a physical grasp or insertion."
    ),
    "replay": (
        "L3 only: recorded joint samples replayed without a robot. It reproduces "
        "the recording, not the world; no sensor, contact or task-success claim."
    ),
}


def build_record(
    *,
    backend: OfflineBackend,
    scene: CellScene,
    chain: Chain,
    config: PerturbationConfig,
    sample_: SampledPerturbation,
    result: TaskResult,
) -> dict[str, Any]:
    payload = {
        "schema": RECORD_SCHEMA,
        "task": "ocu_cell_pick_insert_v1",
        "run_id": task_config_hash(scene, sample_, backend.info.name, 0.02),
        "generated_at": datetime.now(timezone.utc).isoformat(),
        "backend": asdict(backend.info),
        "scene": {"name": scene.name, "hash": scene.scene_hash, "provenance": dict(scene.provenance)},
        "robot_chain": chain_summary(chain),
        "configuration": {"perturbation": asdict(config), "config_hash": config.config_hash},
        "sample": sample_.record(),
        "result": result.summary(),
        "metrics": {
            "success": result.success,
            "placement_error_m": result.placement_error_m,
            "steps": result.steps,
            "sim_time_s": result.sim_time_s,
            "max_ik_residual_m": result.max_ik_residual_m,
            "fault_count": len(result.faults),
        },
        "faults": list(result.faults),
        "limitations": _LIMITATIONS[backend.info.name],
        "hardware_access": "none",
        "truth_source": "simulated",
    }
    return payload


def run_and_record(
    *,
    backend: OfflineBackend,
    scene: CellScene,
    profile: Profile,
    chain: Chain,
    config: PerturbationConfig,
    seed: int | None = None,
) -> dict[str, Any]:
    config = PerturbationConfig(**{**asdict(config), "seed": config.seed if seed is None else seed})
    sample_ = sample(config)
    result = run_cell_task(backend, scene, profile, chain, sample_)
    return build_record(
        backend=backend,
        scene=scene,
        chain=chain,
        config=config,
        sample_=sample_,
        result=result,
    )


def write_record(record: Mapping[str, Any], path: str | Path) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(record, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return target


def load_replay_samples(path: str | Path) -> list[dict[str, Any]]:
    """Read a JSONL replay file: one ``{t_s, positions}`` object per line."""

    samples: list[dict[str, Any]] = []
    for number, line in enumerate(Path(path).read_text(encoding="utf-8").splitlines(), start=1):
        if not line.strip():
            continue
        try:
            payload = json.loads(line)
        except json.JSONDecodeError as exc:
            raise ValueError(f"{path}:{number}: invalid JSON") from exc
        if not isinstance(payload, dict) or "positions" not in payload:
            raise ValueError(f"{path}:{number}: expected an object with positions")
        samples.append(payload)
    if not samples:
        raise ValueError(f"{path}: no replay samples")
    return samples


def sweep(
    *,
    backend_factory,
    scene: CellScene,
    profile: Profile,
    chain: Chain,
    config: PerturbationConfig,
    seeds: Sequence[int],
) -> dict[str, Any]:
    """Run the same configuration over several seeds and summarise outcomes."""

    runs = []
    for seed in seeds:
        sample_ = sample(PerturbationConfig(**{**asdict(config), "seed": seed}))
        backend = backend_factory(seed)
        result = run_cell_task(backend, scene, profile, chain, sample_)
        runs.append(
            {
                "seed": seed,
                "success": result.success,
                "reason": result.reason,
                "placement_error_m": result.placement_error_m,
                "steps": result.steps,
                "sim_time_s": result.sim_time_s,
                "max_ik_residual_m": result.max_ik_residual_m,
            }
        )
    successes = sum(1 for run in runs if run["success"])
    return {
        "count": len(runs),
        "successes": successes,
        "success_rate": successes / len(runs) if runs else 0.0,
        "reasons": sorted({run["reason"] for run in runs}),
        "runs": runs,
    }
