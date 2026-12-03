"""Restore plan 06 starts and score the three ways of continuing them."""
from __future__ import annotations

import json

import numpy as np

from eval_pi05_kit import Episode, TRACES, geometry

STAGES = ("S0", "S1", "S2", "S3", "S4")
CONTROLS = ("model", "human", "hold")
FLAGS = ("released_at_goal", "still_holding_end", "opened_before_reach")
SETTLE_FRAMES = 10
MAX_DRIFT_M = .005
REACH_DISTANCE_M = .05


def handoff_jobs(stage, control, count, seed, exec_steps, *,
                 settle_check="world", settle_target="action"):
    replay = json.loads((TRACES / "results.json").read_text())["results"]
    picked = sorted((r for r in replay if r["status"] == "ok" and r["picked"]),
                    key=lambda r: r["episode"])
    assert len(picked) == 42 and sum(r["placed"] for r in picked) == 36
    selected = [r for r in picked if stage != "S4" or r["placed"]]
    requested = CONTROLS if control == "all" else (control,)
    jobs = []
    for method in requested:
        for repeat in range(2 if method == "model" else 1):
            for row in selected:
                episode = row["episode"]
                if stage == "S0":
                    frame = 0
                elif stage in ("S1", "S2"):
                    frame = row["t_c"] - (90 if stage == "S1" else 15)
                elif stage == "S3":
                    frame = row["first"]["picked"] + 15
                else:
                    frame = row["t_release"] - 15
                # Keep the same noise streams across K=10 and K=50 for each pair.
                generator = np.random.default_rng(np.random.SeedSequence([seed, episode, repeat]))
                jobs.append(dict(
                    episode=len(jobs), mode=f"handoff/{stage}/{method}", stage=stage,
                    control=method, source_episode=episode, source_frame=max(0, frame),
                    seed_index=repeat if method == "model" else None,
                    noise_seed=int(generator.integers(0, 2**62)) if method == "model" else None,
                    exec_steps=exec_steps if method == "model" else None,
                ))
    for job in jobs:
        if settle_check != "world":
            job["settle_check"] = settle_check
        if settle_target != "action":
            job["settle_target"] = settle_target
    if count is not None and not 1 <= count <= len(jobs):
        raise ValueError(f"Requested {count} jobs for {stage}; available {len(jobs)}")
    return jobs[:count], dict(stage=stage, source_pool=len(selected),
                              handoff_control=control, exec_steps=exec_steps)


class HandoffEpisode(Episode):
    def __init__(self, env, job, out, maximum, goal_mode="frame"):
        super().__init__(env, job, out, maximum, goal_mode)
        start = self.start_geometry
        self.closest = start["distance"]
        self.closest_offset = start["offset_xyz"]
        if self.closest < REACH_DISTANCE_M:
            self.record_first("reached", 0)
        from replay_kit import TABLE_Z
        if start["held"] and start["bottom"] - TABLE_Z > .03:
            self.record_first("picked", 0)
        if start["over_goal"]:
            self.record_first("above_goal", 0)

    def initialize(self):
        import mujoco as mj
        from envs.grasp_env import state_to_ctrl
        from replay_kit import finger_centers

        env, job = self.env, self.job
        m, d = env.m, env.d
        t = job["source_frame"]
        check_relative = job.get("settle_check", "world") == "gripper"
        target_qpos = job.get("settle_target", "action") == "qpos"
        path = TRACES / "traj" / f"ep{job['source_episode']:02d}.npz"
        with np.load(path, allow_pickle=False) as trace:
            np.testing.assert_array_equal(trace["joint_names"], [m.joint(j).name for j in range(m.njnt)])
            np.testing.assert_array_equal(trace["joint_qposadr"], m.jnt_qposadr)
            assert trace["frame_index"][t] == t
            # qpos[t] is AFTER actions[t]. The plan intentionally reapplies
            # actions[t] while settling and as the first continuation command.
            qpos = trace["qpos"][t].copy()
            demo_held = bool(trace["finger_contact"][t].all())
            self.demo_actions = trace["actions"][t:t + self.maximum].copy()
        self.start_action = self.demo_actions[0]
        mj.mj_resetData(m, d)
        d.qpos[:] = qpos
        d.qvel[:] = 0
        d.ctrl[:] = state_to_ctrl(np.clip(self.start_action, -100., 100.))
        if target_qpos:
            arm_actuators = [m.actuator(f"act_joint{n}{suffix}").id
                             for suffix in ("", "_R") for n in range(1, 7)]
            arm_joint_ids = m.actuator_trnid[arm_actuators, 0]
            d.ctrl[arm_actuators] = qpos[m.jnt_qposadr[arm_joint_ids]]
        mj.mj_forward(m, d)
        env.obj_z0 = float(d.xpos[env.obj_body, 2])
        env.step_count = 0

        samples = []
        relative_positions = []
        if check_relative:
            hand = m.body("link6_R").id

        def sample():
            row = geometry(env, self.group, self.goal)
            samples.append(row)
            if check_relative:
                center = finger_centers(d, self.group).mean(axis=0)
                rotation = d.xmat[hand].reshape(3, 3)
                relative_positions.append(rotation.T @ (np.asarray(row["xyz"]) - center))

        sample()
        for _ in range(SETTLE_FRAMES):
            if target_qpos:
                # Use the same physics substeps as env.step. The targets are
                # already in actuator units and stay fixed throughout settling.
                for _ in range(env.n_sub):
                    mj.mj_step(m, d)
                env.step_count += 1
            else:
                env.step(self.start_action)
            mj.mj_forward(m, d)
            sample()
        positions = np.asarray([row["xyz"] for row in samples])
        drift = np.linalg.norm(positions - positions[0], axis=1)
        held = [row["held"] for row in samples]
        hold_changed = any(h != demo_held for h in held)
        assert np.isfinite(d.qpos).all() and np.isfinite(drift).all(), "Nonfinite handoff start"
        self.start_geometry = samples[-1]
        self.settle = dict(
            frames=SETTLE_FRAMES, max_box_drift_mm=float(drift.max() * 1000),
            max_box_drift_frame=int(drift.argmax()), replay_held=demo_held,
            held_each_frame=held, hold_changed=hold_changed,
            box_xyz_each_frame=positions.tolist(),
            start_box_xyz=self.start_geometry["xyz"],
            start_distance_cm=self.start_geometry["distance"] * 100,
            start_over_goal=self.start_geometry["over_goal"],
        )
        self.bad_reasons = []
        if check_relative:
            relative = np.asarray(relative_positions)
            relative_drift = np.linalg.norm(relative - relative[0], axis=1)
            assert np.isfinite(relative_drift).all(), "Nonfinite gripper-relative drift"
            self.settle.update(
                max_relative_box_drift_mm=float(relative_drift.max() * 1000),
                max_relative_box_drift_frame=int(relative_drift.argmax()),
                relative_box_xyz_each_frame=relative.tolist(),
            )
            if relative_drift.max() > MAX_DRIFT_M:
                self.bad_reasons.append("relative_box_drift_over_5_mm")
            if not all(held):
                self.bad_reasons.append("two_finger_contact_not_continuous")
        else:
            if drift.max() > MAX_DRIFT_M:
                self.bad_reasons.append("box_drift_over_5_mm")
            if hold_changed:
                self.bad_reasons.append("hold_changed")
        self.gripper_address = int(m.joint("gripper_R").qposadr.item())

    def run_control(self):
        if self.job["control"] == "human":
            actions = self.demo_actions
        elif self.job["control"] == "hold":
            actions = np.repeat(self.start_action[None, :], self.maximum, axis=0)
        else:
            raise ValueError(self.job["control"])
        return self.advance(actions) or self.finish()

    def rejected(self):
        if self.job.get("settle_check") == "gripper":
            return dict(**self.job, status="bad_start", frames=0,
                        bad_start_reasons=self.bad_reasons, settle=self.settle,
                        reason=f"接手起点不稳，盒子相对夹爪最大位移 "
                               f"{self.settle['max_relative_box_drift_mm']:.2f} mm，"
                               f"双指有无全程接触 {all(self.settle['held_each_frame'])}")
        return dict(**self.job, status="bad_start", frames=0,
                    bad_start_reasons=self.bad_reasons, settle=self.settle,
                    reason=f"接手起点不稳，盒子最大位移 {self.settle['max_box_drift_mm']:.2f} mm，"
                           f"夹持有无变化 {self.settle['hold_changed']}")

    def update_record(self, record):
        from envs.grasp_env import GRIPPER_MAX_M
        from replay_kit import TABLE_Z

        started_held = self.start_geometry["held"]
        held_since_release = started_held
        released_at = None
        for frame, row in enumerate(self.rows, 1):
            held_since_release |= row["held"]
            if held_since_release and not any(row["contact"]):
                if row["inside"] and row["bottom"] >= TABLE_Z - .008 and released_at is None:
                    released_at = frame
                held_since_release = False

        reached = self.events.get("reached")
        start_opening = float(self.initial_qpos[self.gripper_address] / GRIPPER_MAX_M * 100)
        openings = [start_opening] + [float(q[self.gripper_address] / GRIPPER_MAX_M * 100) for q in self.qpos]
        before_reach = openings[:reached] if reached is not None else openings
        close = self.events.get("first_close_command")
        # A previously near hand that leaves the 5 cm neighborhood before
        # the first close command is distinguished from a close without grasp.
        distances = [self.start_geometry["distance"]] + [r["distance"] for r in self.rows]
        moved_away = (reached is not None and close is not None and reached < close
                      and any(d >= REACH_DISTANCE_M for d in distances[reached + 1:close]))
        record.update(settle=self.settle, initial_gripper_open_pct=start_opening,
                      reached_at_start=reached == 0, picked_at_start=self.events.get("picked") == 0,
                      released_at_goal=released_at is not None, released_at_goal_frame=released_at,
                      still_holding_end=self.rows[-1]["held"],
                      opened_before_reach=any(value > 50 for value in before_reach),
                      first_close_frame=close, moved_away_before_close=moved_away,
                      final_stable_frames=self.stable_frames,
                      finish_cause=("stable" if self.stable_frames >= 15 else
                                    "max_steps" if len(self.rows) >= self.maximum else "demo_end"))
        record["failure_category"] = failure_category(record)


def failure_category(record):
    if record["placed"]:
        return None
    if record["stage"] == "S2" and not record["picked"]:
        if record["first_close_frame"] is None:
            return "never_closed"
        if record["moved_away_before_close"]:
            return "left_before_close"
        return "closed_without_pick" if record["reached"] else "closed_out_of_reach"
    if not record["reached"]:
        return "never_reached"
    if not record["picked"]:
        return "reached_without_pick"
    if record["drop_in_transit"] or record["dropped"]:
        return "dropped"
    if record["still_holding_end"]:
        return "still_holding"
    if record["tipped"]:
        return "tipped"
    if not record["final_in_inner"]:
        return "outside_goal"
    return "other"
