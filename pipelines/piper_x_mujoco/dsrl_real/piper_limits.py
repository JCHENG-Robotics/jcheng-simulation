"""Build Piper's joint target guard from the 1124-100 LeRobot action parquet files."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .robots import PIPER_KEYS


def measure(data):
    import pyarrow.parquet as pq

    info = json.loads((data / "meta/info.json").read_text())
    names = [k.removesuffix(".pos") for k in PIPER_KEYS]
    source_names = [k.removesuffix(".pos") for k in info["features"]["action"]["names"]]
    if data.name != "1124-100" or source_names != names or info["fps"] != 30:
        raise ValueError("Expected the 30 Hz 1124-100 dataset in Piper key order")
    blocks, sources = [], {}
    for file in sorted((data / "data").rglob("*.parquet")):
        col = pq.read_table(file, columns=["action"]).column("action")
        blocks.append(np.stack(col.to_pylist()))
        with file.open("rb") as stream:
            sources[str(file.relative_to(data))] = hashlib.file_digest(stream, "sha256").hexdigest()
    action = np.concatenate(blocks, axis=0)
    if action.shape != (info["total_frames"], 14) or not np.isfinite(action).all():
        raise ValueError("Invalid 1124-100 action array")
    joints = np.r_[0:6, 7:13]
    qlo, qhi = np.percentile(action[:, joints], [0.5, 99.5], axis=0)
    margin = (qhi - qlo) * .05
    return dict(dataset=data.name, samples=len(action), joint_keys=[PIPER_KEYS[i] for i in joints],
                quantiles=[0.005, 0.995], expansion_per_side=0.05,
                q005=qlo.tolist(), q995=qhi.tolist(),
                lower=np.clip(qlo - margin, -100, 100).tolist(),
                upper=np.clip(qhi + margin, -100, 100).tolist(), parquet_sha256=sources)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(measure(args.data), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
