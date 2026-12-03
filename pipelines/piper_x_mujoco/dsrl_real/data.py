"""Read local LeRobot v3 parquet and camera frames without network or a write to the dataset."""
from pathlib import Path
import json

import av
import numpy as np
import pyarrow.parquet as pq

CAMERAS = ("top", "left_wrist", "right_wrist")


class DemoData:
    def __init__(self, path):
        self.path = Path(path)
        self.info = json.loads((self.path / "meta/info.json").read_text())
        self.fps = self.info["fps"]
        self.meta = {r["episode_index"]: r for file in sorted((self.path/"meta/episodes").rglob("*.parquet"))
                     for r in pq.read_table(file).to_pylist()}
        self.tasks = {r["task_index"]:r["task"] for r in pq.read_table(self.path/"meta/tasks.parquet").to_pylist()}
        self.episodes = {}
        for file in sorted((self.path/"data").rglob("*.parquet")):
            t = pq.read_table(file).to_pandas()
            for i, row in t.groupby("episode_index"):
                if int(i) in self.episodes:
                    raise ValueError(f"Split episode {i} needs explicit joining")
                row = row.sort_values("frame_index")
                state, action = (np.stack(row[k]).astype(np.float32) for k in ("observation.state", "action"))
                assert state.shape == action.shape == (self.meta[i]["length"],14)
                assert np.isfinite(state).all() and np.isfinite(action).all()
                assert np.array_equal(row.frame_index, np.arange(len(row)))
                assert len(set(row.task_index)) == 1
                self.episodes[int(i)] = (state, action, self.tasks[int(row.task_index.iloc[0])])
        assert sorted(self.episodes) == sorted(self.meta) == list(range(self.info["total_episodes"]))
        assert sum(len(p[0]) for p in self.episodes.values()) == self.info["total_frames"]

    def frame(self, episode, i, camera):
        r=self.meta[episode]
        assert 0<=i<r["length"]
        key = f"observation.images.{camera}"
        prefix=f"videos/{key}/"
        p = self.path/self.info["video_path"].format(video_key=key,
             chunk_index=r[prefix+"chunk_index"],file_index=r[prefix+"file_index"])
        expected=r[prefix+"from_timestamp"]+i/self.fps
        with av.open(str(p)) as f:
            s=f.streams.video[0]
            s.thread_count=2
            f.seek(max(0,int((expected-1/self.fps)/s.time_base)), stream=s, backward=True, any_frame=False)
            best=None
            for frame in f.decode(s):
                if frame.pts is None: continue
                time=float(frame.pts*s.time_base)
                if best is None or abs(expected-time)<best[0]: best=(abs(expected-time),frame)
                if time>=expected: break
            if best is None or best[0]>=0.5/self.fps+1e-4:
                raise ValueError(f"Bad timestamp at {episode}/{i}/{camera}: {expected}, {best and best[0]}")
            return best[1].to_ndarray(format="rgb24")

    def observation(self, episode, i):
        state,_,task = self.episodes[episode]
        return dict(state=state[i].copy(), images={c:self.frame(episode,i,c) for c in CAMERAS}, task=task)
