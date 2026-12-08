"""Exercise G2 nominal partitioning without vendor assets."""

from __future__ import annotations

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def checker():
    path = Path(__file__).resolve().parents[1] / "scripts/kic_check_capture_design.py"
    spec = importlib.util.spec_from_file_location("kic_check_capture_design", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def chain(checker):
    def forward(joints):
        angle = joints["joint1"]
        cosine, sine = np.cos(angle), np.sin(angle)
        transform = np.eye(4)
        transform[:2, :2] = [[cosine, -sine], [sine, cosine]]
        return {"link6": transform}

    return SimpleNamespace(
        forward=forward,
        joints={name: SimpleNamespace(lower=-2.0, upper=2.0) for name in checker.JOINTS},
        fingerprint="test-reference",
    )


@pytest.fixture
def design(checker):
    return {
        "schema": checker.DESIGN_SCHEMA,
        "poses": [
            {
                "pose_group_id": f"pose-{index:02d}",
                "partition": "fit" if index < 20 else "held_out",
                "joint_positions_rad": [float(value)] * 6,
            }
            for index, value in enumerate(np.linspace(-1, 1, 25))
        ],
    }


def test_held_out_changes_digest_but_never_enters_fit_information(checker, chain, design, monkeypatch):
    used = []

    def information_matrix(model, poses, **_):
        assert model is chain
        used.append(poses.tolist())
        return np.eye(9)

    monkeypatch.setattr(checker, "information_matrix", information_matrix)
    original = checker.assess_design(design, chain)
    design["poses"][-1]["joint_positions_rad"][0] += 0.1
    changed = checker.assess_design(design, chain)
    assert original["design_status"] == changed["design_status"] == "PASS"
    assert original["nominal_pose_counts"] == {"fit": 20, "held_out": 5}
    assert used[0] == used[1] == [row["joint_positions_rad"] for row in design["poses"][:20]]
    assert original["design_sha256"] != changed["design_sha256"]
    assert original["physical_capture"] == "NOT_EVALUATED"


@pytest.mark.parametrize(("field", "reason"), [
    ("pose_group_id", "unique pose_group_id"),
    ("joint_positions_rad", "nominal joint state already assigned"),
])
def test_reuse_between_partitions_is_rejected(checker, chain, design, field, reason):
    design["poses"][-1][field] = design["poses"][0][field]
    with pytest.raises(ValueError, match=reason):
        checker.assess_design(design, chain)


def test_incomplete_design_stays_blocked_even_with_full_rank(checker, chain, design, monkeypatch):
    monkeypatch.setattr(checker, "information_matrix", lambda *_args, **_kwargs: np.eye(9))
    design["poses"].pop()
    result = checker.assess_design(design, chain)
    assert result["design_status"] == "BLOCKED"
    assert result["nominal_pose_counts"]["held_out"] == 4
