"""Exercise the return controller and episode boundaries on MockBiPiper only."""
import argparse
from contextlib import contextmanager, redirect_stdout
import io
import json
import logging
import os
from pathlib import Path
from unittest.mock import patch

import numpy as np

from .keys import KeyReader
from .labelers import KeyLabeler
from .loop import FakeBackend, parser, series
from .piper_home import DEFAULT_HOME
from .placement import Placement
from .robots import PIPER_KEYS, PiperRobot
from .test_piper import MockBiPiper

HOME = np.array(json.loads(DEFAULT_HOME.read_text())["home"])
IDLE = [0, -100, 100, 0, -10, 0, 20.]
BASE = np.r_[HOME, IDLE]


class HoldSpy(PiperRobot):
    def __init__(self, device, placement, delta=1.):
        super().__init__(_robot=device)
        self.configure_return(DEFAULT_HOME, delta, placement)
        self.holds = []
        self.connect()

    def hold(self):
        self.holds.append(len(self._robot.commands))
        super().hold()


def device(q=BASE, alpha=1.):
    mock = MockBiPiper(image_unit="uint8", alpha=alpha)
    mock.position = np.asarray(q).copy()
    mock.last_target = mock.position.copy()
    return mock


@contextmanager
def pipe():
    rd, wr = os.pipe()
    try:
        with KeyReader(rd) as reader:
            yield reader, lambda key: os.write(wr, key)
    finally:
        os.close(rd)
        os.close(wr)


def commands(mock, start=0):
    return np.array([[cmd[k] for k in PIPER_KEYS] for cmd in mock.commands[start:]])


def changed(q, sent):
    return np.abs(np.diff(np.vstack([q, sent]), axis=0))


def unit_checks(placement):
    results = {}
    mock = device()
    r = HoldSpy(mock, placement)
    try:
        r.reset(None, 0)
        rng = np.random.default_rng(15)
        original = [r.state()[:6]]
        for _ in range(12):
            # Random zig-zag with a bias away from home so the reverse route must run.
            move = rng.uniform(-1.8, 1.8, 6)
            move[0] = rng.uniform(.5, 1.8)
            move[1:3] = [1.5, -1.5]
            q = np.r_[original[-1] + move, HOME[6], IDLE]
            original.append(r.send_action(q)[:6])
        r.hold()
        n = len(mock.commands)
        with pipe() as (keys, _):
            row = r.return_home(keys)
        sent = commands(mock, n)
        assert row["route"] == "reverse" and row["result"] == "ok", row
        assert changed(np.r_[original[-1], HOME[6], IDLE], sent).max() <= 1.00001
        distance = np.max(np.abs(sent[:, None, :6] - np.asarray(original)[None, :, :]), axis=-1)
        assert distance.min(axis=1).max() <= 1.00001
        cursor = -1
        for waypoint in reversed(original[:-1]):
            matches = np.flatnonzero(np.max(np.abs(sent[cursor+1:, :6] - waypoint), axis=1) < 1e-5)
            assert len(matches), waypoint
            cursor += int(matches[0]) + 1
        assert np.array_equal(sent[:, 7:], np.tile(IDLE, (len(sent), 1)))
        results["reverse"] = {**row, "max_path_distance": float(distance.min(axis=1).max())}
    finally:
        r.close()

    start = BASE + np.array([4, 5, -6, 3, 2, -5, 0] + [0]*7)
    mock = device(start, alpha=.35)
    r = HoldSpy(mock, placement, delta=.5)
    try:
        with pipe() as (keys, _):
            row = r.return_home(keys)
        sent = commands(mock)
        changes = changed(start, sent)
        pitch, rotate = [1, 2, 4], [0, 3, 5]
        boundary = int(np.flatnonzero((changes[:, rotate] > 1e-5).any(axis=1))[0])
        assert row["route"] == "staged" and row["result"] == "ok", row
        assert boundary > 0 and np.all(changes[:boundary, rotate] < 1e-5)
        assert np.all(changes[boundary:, pitch] < 1e-5)
        assert changes.max() <= .50001
        assert np.array_equal(sent[:, 7:], np.tile(IDLE, (len(sent), 1)))
        results["staged"] = {**row, "first_rotation_command": boundary+1}
        with pipe() as (keys, _):
            # A new path-free attempt reads the current pose.
            r.configure_return(DEFAULT_HOME, 1., placement)
            direct = r.return_home(keys)
        assert direct["route"] == "already_home" and direct["steps"] == 0 and direct["result"] == "ok"
        results["already_home"] = direct
    finally:
        r.close()

    mock = device(start)
    r = HoldSpy(mock, placement)
    try:
        with pipe() as (keys, send):
            orig_send = mock.send_action
            orig_wait = keys.wait
            def first_then_pause(action):
                got = orig_send(action)
                if len(mock.commands) == 1:
                    send(b"!")
                return got
            def confirm(valid):
                assert r._held and len(mock.commands) == r.holds[-1] == 1
                send(b"R")
                return orig_wait(valid)
            with patch.object(mock, "send_action", first_then_pause), patch.object(keys, "wait", confirm):
                row = r.return_home(keys)
        assert row["result"] == "ok" and row["interrupted"] and row["pauses"] == 1, row
        results["pause_resume"] = {**row, "held_at_command": 1}
    finally:
        r.close()

    for pct in (57., 90.):
        q = BASE.copy()
        q[6] = pct
        mock = device(q)
        r = HoldSpy(mock, placement)
        try:
            with pipe() as (keys, send):
                orig_wait = keys.wait
                def confirm(valid):
                    assert r._held and not mock.commands and mock.position[6] == 57
                    send(b"R")
                    return orig_wait(valid)
                with patch.object(keys, "wait", confirm):
                    row = r.return_home(keys)
            assert row["result"] == "ok" and mock.position[6] <= 5, row
            assert row["gripper"] == ("box_confirmed_close" if pct == 57 else "auto_close")
            assert changed(q, commands(mock)).max() <= 1.00001
            results[f"grip_{pct:g}"] = row
        finally:
            r.close()

    mock = device(start)
    r = HoldSpy(mock, placement)
    try:
        def inject_drift(action):
            values = original_send(action)
            mock.position[7] += 3
            return values
        original_send = mock.send_action
        with pipe() as (keys, _), patch.object(mock, "send_action", inject_drift):
            with LogCapture() as logs:
                row = r.return_home(keys)
        assert "locked arm >2" in logs.getvalue() and row["idle_max_err"] > 2
        results["locked_drift_alarm"] = True
    finally:
        r.close()
    return results


class LogCapture(io.StringIO):
    def __enter__(self):
        self.logger = logging.getLogger("dsrl_real.robots")
        self.handler = logging.StreamHandler(self)
        self.logger.addHandler(self.handler)
        return self

    def __exit__(self, *_):
        self.logger.removeHandler(self.handler)


def sac_and_failed_gate(out, placement_file):
    from .sac import SAC

    pos = Placement(placement_file, fixed=True)
    mock = device()
    robot = HoldSpy(mock, pos.raw)
    a = parser().parse_args(["--robot", "piper", "--mode", "sac"])
    agent = SAC(14, "cpu", capacity=8)

    class MovingBackend(FakeBackend):
        def act(self, obs, z=None):
            feat = self.features(obs)
            goal = obs["state"].copy()
            goal[0] += 9
            return np.tile(goal, (50, 1)), feat

    try:
        with pipe() as (keys, send):
            original_send, original_wait = mock.send_action, keys.wait
            reads_at_failure = None
            def scripted_wait(valid):
                nonlocal reads_at_failure
                if " " in valid:
                    send(b" ")
                elif reads_at_failure is None:
                    send(b"R")
                else:
                    assert robot._held and mock.reads-reads_at_failure == 3
                    send(b"Q")
                return original_wait(valid)
            def scripted_send(action):
                nonlocal reads_at_failure
                ret = original_send(action)
                n = len(mock.commands)
                if n == 2:
                    send(b"X")
                elif n == 3:
                    reads_at_failure = mock.reads
                    mock.read_failures = 3
                return ret
            printed = io.StringIO()
            with patch.object(keys, "wait", scripted_wait), patch.object(mock, "send_action", scripted_send):
                with redirect_stdout(printed):
                    assert not series(a, robot, MovingBackend(), KeyLabeler(keys), pos, out/"sac",
                                      "sac", 2, agent, return_keys=keys)
        (out/"sac_failed_gate.log").write_text(printed.getvalue())
        assert "HOME FAIL" in printed.getvalue() and "READY ep=1" not in printed.getvalue()
        rows = [json.loads(line) for line in (out/"returns.jsonl").read_text().splitlines()]
        assert len(rows) == 1 and rows[0]["result"] == "fail" and rows[0]["steps"] == 1
        assert "Three consecutive" in rows[0]["reason"]
        ep = out/"sac"/"ep_0000"
        row = json.loads((ep/"episode.json").read_text())
        assert row["steps"] == 2 and row["chunks"] == agent.replay.size == 1
        assert len(mock.commands) == 3 and robot._held
        np.testing.assert_allclose(np.load(ep/"actions.npy"), commands(mock)[:2])
        np.testing.assert_allclose(agent.replay.z[0], np.load(ep/"noise_z.npy")[0])
        np.testing.assert_allclose(agent.replay.x[0], np.load(ep/"states.npy")[0]/100)
        np.testing.assert_allclose([row["reward"], agent.replay.r[0]], [-.21, -.21])
        assert agent.replay.d[0] == 1 and row["label_key"] == "x"
        return dict(three_failures=True, home_fail=True, next_ready=False, policy_actions=2,
                    return_actions=1, replay_entries=1, reward=row["reward"])
    finally:
        robot.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--placement", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    placement = json.loads(a.placement.read_text())
    results = unit_checks(placement)
    results["sac_failed_gate"] = sac_and_failed_gate(a.out, a.placement)
    results["errors"] = 0
    (a.out/"result.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
