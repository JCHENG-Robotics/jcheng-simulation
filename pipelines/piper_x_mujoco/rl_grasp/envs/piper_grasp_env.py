# -*- coding: utf-8 -*-
"""PiPER-X 单臂抓取环境（Gymnasium 接口）。

任务: 抓取桌上的粉色圆柱(Ø50x150mm), 举到目标点。
参考 MJLab lift_cube:
    观测 = joint_pos_rel(7) + joint_vel(7) + ee_to_cube(3) + cube_to_goal(3) + last_action(7)
    动作 = 当前关节角 + scale * action  (逐关节裁剪)
    奖励 = reaching*(1+bringing) + precise + 速率/限位/速度惩罚
"""
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import rl_config as C          # noqa: E402
import rewards as Rw           # noqa: E402

import gymnasium as gym        # noqa: E402
from gymnasium import spaces   # noqa: E402

_MODEL_CACHE = {}


def _load_model():
    if "m" not in _MODEL_CACHE:
        _MODEL_CACHE["m"] = mujoco.MjModel.from_xml_path(C.SCENE)
    return _MODEL_CACHE["m"]


class PiperGraspEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, cfg=None, seed=None, randomize=True):
        super().__init__()
        self.cfg = cfg or {}
        self.randomize = randomize
        self.rng = np.random.default_rng(seed)

        self.m = _load_model()
        self.d = mujoco.MjData(self.m)
        self._apply_contact_params()

        e = C.ENV
        suf = "" if e["arm"] == "left" else "_R"

        # ---- 关节 / 执行器 ----
        self.arm_joints = [f"joint{i}{suf}" for i in range(1, 7)]
        self.grip_joint = f"gripper{suf}"
        self.joints = self.arm_joints + [self.grip_joint]
        self.n_arm = 6
        self.n_act = 7

        self.j_qpos = np.array([self.m.jnt_qposadr[self.m.joint(j).id] for j in self.joints])
        self.j_dof = np.array([self.m.jnt_dofadr[self.m.joint(j).id] for j in self.joints])
        self.j_lo = np.array([self.m.jnt_range[self.m.joint(j).id][0] for j in self.joints])
        self.j_hi = np.array([self.m.jnt_range[self.m.joint(j).id][1] for j in self.joints])

        self.act_ids = np.array([self.m.actuator(f"act_{j}").id for j in self.joints])

        # ---- 另一只臂（保持不动）----
        other = "_R" if suf == "" else ""
        self.other_joints = [f"joint{i}{other}" for i in range(1, 7)] + [f"gripper{other}"]
        self.o_qpos = np.array([self.m.jnt_qposadr[self.m.joint(j).id] for j in self.other_joints])
        self.o_act = np.array([self.m.actuator(f"act_{j}").id for j in self.other_joints])

        # ---- 末端 / 物块 ----
        self.ee_bodies = [self.m.body(f"gripper_link1{suf}").id,
                          self.m.body(f"gripper_link2{suf}").id]
        self.obj_body = self.m.body("target").id
        self.pad_geoms = [g for g in range(self.m.ngeom)
                          if self.m.geom_bodyid[g] in self.ee_bodies
                          and self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
        self.obj_qadr = self.m.jnt_qposadr[self.m.joint("target_free").id]

        # ---- 碰撞检测(末端 vs 桌面/地面)----
        self.ee_geoms = set()
        for b in ("link5", "link6", f"gripper_link1{suf}", f"gripper_link2{suf}"):
            try:
                bid = self.m.body(b + (suf if not b.endswith(suf) else "")).id
            except Exception:
                continue
            for g in range(self.m.ngeom):
                if self.m.geom_bodyid[g] == bid:
                    self.ee_geoms.add(g)
        self.ground_geoms = {g for g in range(self.m.ngeom)
                             if self.m.geom_bodyid[g] == 0
                             or "table" in (mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY,
                                                              self.m.geom_bodyid[g]) or "")}

        # ---- 时间 ----
        self.timestep = float(self.m.opt.timestep)
        self.n_sub = max(1, int(round(1.0 / (e["control_hz"] * self.timestep))))
        self.max_steps = int(round(e["episode_s"] * e["control_hz"]))

        # ---- 动作缩放 ----
        self.scale = np.array([e["scale_j1_3"]] * 3 + [e["scale_j4_6"]] * 3 + [e["scale_gripper"]])

        # ---- 空间 ----
        self.action_space = spaces.Box(-1.0, 1.0, (self.n_act,), dtype=np.float32)
        obs_dim = self.n_act * 2 + 6 + self.n_act      # q(7)+qd(7)+rel(3+3)+last_a(7) = 27
        self.observation_space = spaces.Box(-np.inf, np.inf, (obs_dim,), dtype=np.float32)

        self.q_default = np.zeros(self.n_act)
        self.table_z = 0.38
        self.obj_pos = np.zeros(3)
        self.target = np.array(C.ENV["target"], dtype=np.float64)
        self.prev_action = np.zeros(self.n_act)
        self.steps = 0

    def _apply_contact_params(self):
        """调硬接触, 避免夹持时蠕变下滑 (MuJoCo 默认 solref=0.02 太软)。"""
        if not C.CONTACT.get("enabled", False):
            return
        sr = C.CONTACT["solref"]
        si = C.CONTACT["solimp"]
        for g in list(getattr(self, "ee_geoms", [])) + [
                g for g in range(self.m.ngeom)
                if self.m.geom_bodyid[g] == self.m.body("target").id]:
            self.m.geom_solref[g][0] = sr
            self.m.geom_solimp[g][:3] = si

    # ------------------------------------------------------------- 内部
    def _ee_pos(self):
        """TCP = 垫片质心（与视觉环境一致）。"""
        if getattr(self, "pad_geoms", None):
            return np.mean([self.d.geom_xpos[g] for g in self.pad_geoms], axis=0)
        return 0.5 * (self.d.xpos[self.ee_bodies[0]] + self.d.xpos[self.ee_bodies[1]])

    def _place_object(self):
        e = C.ENV
        x = self.rng.uniform(*e["obj_x"])
        y = self.rng.uniform(*e["obj_y"])
        yaw = self.rng.uniform(*e["obj_yaw"])
        r = float(self.m.geom_size[self.m.geom_bodyid == self.obj_body][0][0]) \
            if np.any(self.m.geom_bodyid == self.obj_body) else 0.025
        self.d.qpos[self.obj_qadr + 0] = x
        self.d.qpos[self.obj_qadr + 1] = y
        self.d.qpos[self.obj_qadr + 2] = 0.38 + r          # 桌面 0.38 + 半径
        self.d.qpos[self.obj_qadr + 3:self.obj_qadr + 7] = [
            np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]

    def _randomize_friction(self):
        if not C.DR["enabled"]:
            return
        for g in self.ee_geoms:
            if self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                pass
            self.m.geom_friction[g, 0] = self.rng.uniform(*C.DR["friction_slide"])
            self.m.geom_friction[g, 1] = self.rng.uniform(*C.DR["friction_spin"])
            self.m.geom_friction[g, 2] = self.rng.uniform(*C.DR["friction_roll"])

    def _obs(self):
        q = self.d.qpos[self.j_qpos]
        qd = self.d.qvel[self.j_dof]
        ee = self._ee_pos()
        obj = self.d.xpos[self.obj_body]
        return np.concatenate([
            q - self.q_default,
            qd,
            obj - ee,
            self.target - obj,
            self.prev_action,
        ]).astype(np.float32)

    def _contacts_force(self):
        f = np.zeros(6)
        total = 0.0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g1, g2 = c.geom1, c.geom2
            hit = (g1 in self.ee_geoms and g2 in self.ground_geoms) or \
                  (g2 in self.ee_geoms and g1 in self.ground_geoms)
            if not hit:
                continue
            mujoco.mj_contactForce(self.m, self.d, i, f)
            total += float(np.linalg.norm(f[:3]))
        return total

    def _reward(self):
        r = C.REWARD
        ee = self._ee_pos()
        obj = self.d.xpos[self.obj_body].copy()
        q = self.d.qpos[self.j_qpos]
        qd = self.d.qvel[self.j_dof]

        rew = r["w_lift"] * Rw.staged_position_reward(
            ee, obj, self.target, r["reaching_std"], r["bringing_std"])
        rew += r["w_precise"] * Rw.bring_object_reward(obj, self.target, r["precise_std"])
        rew += r["w_height"] * Rw.object_lift_reward(obj, self.table_z, r["height_range"])
        rew += r["w_action_rate"] * Rw.action_rate_penalty(self.prev_action, self._applied)
        rew += r["w_vel_hinge"] * Rw.joint_velocity_hinge(qd, r["vel_max"])
        rew += r["w_joint_limits"] * Rw.joint_position_limit_penalty(q, self.j_lo, self.j_hi)
        return float(rew)

    # ------------------------------------------------------------- 接口
    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d)

        self.d.qpos[self.j_qpos] = self.q_default
        self.d.qpos[self.o_qpos] = 0.0
        self.d.ctrl[self.o_act] = 0.0
        self._place_object()
        if self.randomize:
            self._randomize_friction()

        self.d.qvel[:] = 0.0
        mujoco.mj_forward(self.m, self.d)

        self.prev_action = np.zeros(self.n_act)
        self._applied = np.zeros(self.n_act)
        self.steps = 0
        return self._obs(), {}

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        q_now = self.d.qpos[self.j_qpos].copy()
        q_des = np.clip(q_now + self.scale * a, self.j_lo, self.j_hi)
        self.d.ctrl[self.act_ids] = q_des
        self.d.ctrl[self.o_act] = 0.0

        for _ in range(self.n_sub):
            mujoco.mj_step(self.m, self.d)

        self._applied = a
        rew = self._reward()

        self.steps += 1
        obj = self.d.xpos[self.obj_body]
        dist = float(np.linalg.norm(obj - self.target))
        success = dist < C.REWARD["success_dist"]

        force = self._contacts_force()
        crashed = force > C.ENV["ee_ground_force"]
        terminated = bool(success or crashed)
        truncated = bool(self.steps >= self.max_steps)

        self.prev_action = a
        info = {"success": success, "dist": dist, "force": force, "steps": self.steps}
        return self._obs(), rew, terminated, truncated, info

    def render(self):
        raise NotImplementedError("状态观测版不渲染; 需要图像时另写 vision 版")
