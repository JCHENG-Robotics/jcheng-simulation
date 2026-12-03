"""Compute and validate the 1124-100 Piper return pose from observed states."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path

import numpy as np

from .robots import DEFAULT_LIMITS, PIPER_KEYS

DEFAULT_HOME = Path(__file__).with_name("piper_home.json")


def load_home(path, low, high):
    raw = json.loads(Path(path).expanduser().read_text())
    home = np.asarray(raw["home"], dtype=float)
    tol = np.asarray(raw["tolerance"]["joints"], dtype=float)
    closed = float(raw["tolerance"]["gripper_closed_pct"])
    if (raw["keys"] != list(PIPER_KEYS[:7]) or home.shape != (7,)
            or not np.isfinite(home).all() or not np.all((low <= home[:6]) & (home[:6] <= high))
            or tol.shape != (6,) or not np.all(np.isfinite(tol) & (tol > 0))
            or not 0 <= home[6] <= closed <= 5):
        raise ValueError(f"Invalid Piper home pose or tolerance in {path}")
    return home, tol, closed


def measure(data):
    from .data import DemoData

    data = data.resolve()
    demo = DemoData(data)
    names = [k.removesuffix(".pos") for k in PIPER_KEYS]
    expected = demo.info["features"]["observation.state"]["names"]
    if (data.name != "1124-100" or demo.fps != 30 or len(demo.episodes) != 101
            or [k.removesuffix(".pos") for k in expected] != names):
        raise ValueError("Expected 101 episodes of 30 Hz 1124-100 in Piper state order")
    first = np.stack([s[0, :7] for s, _, _ in demo.episodes.values()]).astype(float)
    last = np.stack([s[-1, :7] for s, _, _ in demo.episodes.values()]).astype(float)
    grip = np.r_[first[:, 6], last[:, 6]]
    home, last_median, std = np.median(first, axis=0), np.median(last, axis=0), first.std(axis=0)
    for measured, described in (
        (home, [.5, -100., 100., 16.6, 1., -2.8, .3]),
        (last_median, [.5, -100., 100., 16.1, 1.2, -4.6, .3]),
        (std, [2.9, 3.7, 2.6, 9.2, 7.5, 5.4, 2.0]),
        ([grip.min(), grip.max()], [.2, 19.7]),
    ):
        if np.max(np.abs(measured - np.asarray(described))) > .5:
            raise ValueError(f"1124-100 differs from plan by >0.5: {measured}; expected {described}")
    bounds = json.loads(DEFAULT_LIMITS.read_text())
    if not np.all((np.asarray(bounds["lower"][:6]) <= home[:6])
                  & (home[:6] <= np.asarray(bounds["upper"][:6]))) or not 0 <= home[6] <= 5:
        raise ValueError(f"1124-100 home is outside the Piper guard: {home}")
    return dict(keys=list(PIPER_KEYS[:7]), home=home.tolist(),
                tolerance=dict(joints=[2.] * 6, gripper_closed_pct=5.),
                source=dict(dataset_path=str(data), episodes=len(first),
                            computed_utc=datetime.now(timezone.utc).isoformat(),
                            first_std=std.tolist(), last_median=last_median.tolist(),
                            endpoint_gripper_pct=[float(grip.min()), float(grip.max())]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data", type=Path, required=True)
    p.add_argument("--out", type=Path, default=DEFAULT_HOME)
    a = p.parse_args()
    a.out.write_text(json.dumps(measure(a.data), indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
