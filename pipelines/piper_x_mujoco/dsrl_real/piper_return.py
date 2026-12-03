"""Piper return motion, separate from the episode and policy interfaces."""
from collections import deque
import math
import time

import numpy as np

from .piper_home import load_home
from .robots import PIPER_HZ, PIPER_KEYS, PiperEpisodeFault

EPS = 1e-5  # Adapter state and applied targets are float32.
PITCH = [1, 2, 4]
ROTATE = [0, 3, 5]


class ReturnQuit(Exception):
    pass


class PiperReturn:
    def __init__(self, robot, home_json, max_delta, calibration):
        self.robot = robot
        self.home, self.tol, self.closed = load_home(home_json, robot._low, robot._high)
        if not math.isfinite(max_delta) or not 0 < max_delta <= robot.config.max_delta:
            raise ValueError("Return max delta must be positive and at most the Piper policy delta")
        self.delta = max_delta
        cal = calibration["grasp_opening"]
        self.box_lo, self.box_hi = map(float, cal.get("return_box_range_pct", [40, 75]))
        if not self.closed < self.box_lo <= float(cal["median_pct"]) <= self.box_hi <= 100:
            raise ValueError("Return box range must contain the placement grasp calibration")
        self.reset(None)

    def reset(self, start):
        self.start = None if start is None else start[:6].copy()
        self.path = []
        self.targets = None
        self.route = "undetermined"
        self.previous = None
        self.grip = None
        self.grip_mode = None

    def _plan(self):
        r = self.robot
        q = r._state
        if r._idle is None:
            r._idle = q[7:].copy()
        self.grip = float(q[6])
        self.previous = (r._last_target if r._last_target is not None else q).astype(float)
        self.previous[6] = self.grip
        # A measured home pose can be transient if the last goal is still away from home.
        if self._joint_ok() and np.all(np.abs(self.previous[:6] - self.home[:6]) <= self.tol):
            self.route, goals = "already_home", []
        elif self.path:
            self.route = "reverse"
            goals = [(np.asarray(v, dtype=float), None)
                     for v in [*reversed(self.path), self.start, self.home[:6]]]
        else:
            self.route = "staged"
            # Hold the other axes at their last applied targets at each stage.
            goals = [(self.home[:6], PITCH), (self.home[:6], ROTATE)]
            print("RETURN staged: 分段直线未在真机验证；请有人守急停，观察托盘和盒子。", flush=True)
        self.targets = deque(goals)

    def _poll(self, keys, row, timeout=0.):
        key = keys.read(timeout)
        if key is None and not keys.eof:
            return
        self.robot.hold()
        row["interrupted"] = True
        row["pauses"] += 1
        print("RETURN PAUSED: R 继续, Q 退出", flush=True)
        if keys.eof or keys.wait({"r", "q"}) != "r":
            raise ReturnQuit
        if self.robot.hold_failed:
            raise PiperEpisodeFault("Piper hold failed during return")
        self.robot._read_state()

    def _send(self, keys, row, joints, grip):
        r = self.robot
        self._poll(keys, row)
        desired = np.r_[joints, grip, r._idle]
        low = np.maximum(r._low, self.previous[:6] - self.delta)
        high = np.minimum(r._high, self.previous[:6] + self.delta)
        if (low > high + EPS).any():
            raise PiperEpisodeFault("Cannot enter the data guard within a limited return step")
        if ((joints < low - EPS) | (joints > high + EPS)).any():
            raise PiperEpisodeFault("Return waypoint would exceed its step or data guard")
        desired[:6] = np.clip(joints, r._low, r._high)
        if abs(grip - self.previous[6]) > min(3., self.delta) + EPS:
            raise PiperEpisodeFault("Return gripper step exceeds the limit")
        r._held = False
        started = time.monotonic()
        try:
            raw = r._robot.send_action(dict(zip(PIPER_KEYS, map(float, desired))))
            applied = r._positions(raw)
        except Exception as exc:
            # A transport exception can occur after one arm has accepted its command.
            # Its command state is unknown, so never continue from an assumed target.
            r._return_send_uncertain = True
            raise PiperEpisodeFault("Piper return command failed; command state unknown") from exc
        r._last_target = applied
        change = float(max(np.max(np.abs(desired[:7] - self.previous[:7])),
                           np.max(np.abs(applied[:7] - self.previous[:7]))))
        row["steps"] += 1
        row["max_step_delta"] = max(row["max_step_delta"], change)
        self.previous = applied.astype(float)
        if change > self.delta + EPS or not np.all(
                (r._low - EPS <= applied[:6]) & (applied[:6] <= r._high + EPS)):
            raise PiperEpisodeFault("Piper applied return command exceeded its step or data guard")
        self._poll(keys, row, max(0., started + 1 / PIPER_HZ - time.monotonic()))
        r._read_state()

    def _joint_ok(self):
        return bool(np.all(np.abs(self.robot._state[:6] - self.home[:6]) <= self.tol))

    def _follow(self, keys, row, goal, axes):
        delta = self.delta
        done = min(.02, delta / 4)
        stalled = 0
        while True:
            current = self.previous[:6]
            gap = goal - current
            if axes is not None:
                inactive = np.ones(6, dtype=bool)
                inactive[axes] = False
                gap[inactive] = 0.
            distance = float(np.max(np.abs(gap)))
            if distance <= done:
                return
            joints = current + gap * min(1., delta / distance)
            self._send(keys, row, joints, self.grip)
            remainder = np.abs(goal - self.previous[:6])
            remaining = float(np.max(remainder if axes is None else remainder[axes]))
            stalled = 0 if remaining < distance - EPS else stalled + 1
            if stalled >= PIPER_HZ:
                raise PiperEpisodeFault("Return joint targets stopped progressing")

    def _settle(self, keys, row, predicate):
        for _ in range(PIPER_HZ + 1):
            if predicate():
                return True
            self._poll(keys, row, 1 / PIPER_HZ)
            self.robot._read_state()
        return False

    def _move(self, keys, row):
        r = self.robot
        if r.hold_failed or r._return_send_uncertain:
            raise PiperEpisodeFault("Piper hold or command state is unsafe to retry")
        # The operator explicitly requested recovery. Do not call reset or clear its path.
        r._fault = None
        self._poll(keys, row)
        r._read_state()
        if self.targets is None:
            self._plan()
        while self.targets:
            goal, axes = self.targets[0]
            self._follow(keys, row, goal, axes)
            if axes is PITCH and not self._settle(
                    keys, row, lambda: np.all(np.abs(r._state[PITCH] - self.home[PITCH]) <= self.tol[PITCH])):
                raise PiperEpisodeFault("Pitch joints did not reach home tolerance before rotation")
            self.targets.popleft()
        if not self._settle(keys, row, self._joint_ok):
            raise PiperEpisodeFault("Return joint positions did not reach home tolerance")
        grip = float(r._state[6])
        if self.grip_mode is None and grip <= self.closed:
            row["gripper"] = "already_closed"
            return
        if self.grip_mode is None and self.box_lo <= grip <= self.box_hi:
            r.hold()
            row["gripper"] = "possible_box_wait"
            print("RETURN GRIPPER: 请取走盒子后按 R 合爪，Q 退出", flush=True)
            if keys.wait({"r", "q"}) != "r":
                raise ReturnQuit
            if r.hold_failed:
                raise PiperEpisodeFault("Piper hold failed before gripper close")
            r._read_state()
            # Removal may change the reading. Restart the bounded closure from that position.
            self.previous[6] = float(r._state[6])
            self.grip_mode = "box_confirmed_close"
        elif self.grip_mode is None:
            if row["steps"] == 0 and self.route == "already_home":
                self.previous[6] = grip
            self.grip_mode = "auto_close"
        row["gripper"] = self.grip_mode
        # After the arm is in tolerance, preserve its applied joint targets.
        while (gap := float(self.home[6] - self.previous[6])) < -EPS:
            before = self.previous[6]
            self._send(keys, row, self.previous[:6], before + max(-min(3., self.delta), gap))
            if self.previous[6] >= before - EPS:
                raise PiperEpisodeFault("Return gripper target stopped progressing")
            if not self._joint_ok():
                raise PiperEpisodeFault("Arm left home tolerance while closing the gripper")
        if not self._settle(keys, row, lambda: r._state[6] <= self.closed and self._joint_ok()):
            raise PiperEpisodeFault("Return gripper or joint positions did not reach tolerance")

    def run(self, keys):
        r = self.robot
        start = time.monotonic()
        row = dict(route=self.route, steps=0, max_step_delta=0., gripper="not_processed",
                   interrupted=False, pauses=0, result="ok", reason=None)
        try:
            self._move(keys, row)
            # Catch a stop between the last observation and publishing HOME OK.
            self._poll(keys, row)
            if not self._joint_ok() or r._state[6] > self.closed:
                raise PiperEpisodeFault("Home readings changed before completion")
        except (ReturnQuit, KeyboardInterrupt):
            row.update(result="quit", interrupted=True)
        except PiperEpisodeFault as exc:
            row.update(result="fail", reason=str(exc))
        finally:
            r.hold()
        if r.hold_failed and row["result"] != "quit":
            row.update(result="fail", reason="Piper hold failed")
        errors = None if r._state is None else np.abs(r._state[:6] - self.home[:6])
        row.update(route=self.route, duration_s=time.monotonic()-start,
                   joint_errors=None if errors is None else errors.tolist(),
                   max_err=None if errors is None else float(errors.max()),
                   gripper_pct=None if errors is None else float(r._state[6]),
                   idle_max_err=None if errors is None or r._idle is None else
                   float(np.max(np.abs(r._state[7:] - r._idle))))
        return row
