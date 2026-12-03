# -*- coding: utf-8 -*-
"""视觉环境 (mjlab 架构): 观测分组 dict。

返回:
    obs = {
        "actor":  (21,) 关节角/速度/上一步动作
        "camera": (3, H, W) 或 (F*3, H, W) 叠帧, uint8
        "critic": (33,) 本体感知 + 特权(相对向量/轴向/高度)
    }
"""
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import vision_config as V    # noqa: E402
import rewards as Rw         # noqa: E402

import gymnasium as gym      # noqa: E402
from gymnasium import spaces  # noqa: E402

_MODEL_CACHE = {}
_RENDERERS = {}          # (H, W) -> Renderer  (EGL 每个进程只允许一个上下文)


def _get_renderer(m, h, w):
    key = (h, w)
    if key not in _RENDERERS:
        _RENDERERS[key] = mujoco.Renderer(m, h, w)
    return _RENDERERS[key]


def _load_model():
    if "m" not in _MODEL_CACHE:
        _MODEL_CACHE["m"] = mujoco.MjModel.from_xml_path(V.SCENE)
    return _MODEL_CACHE["m"]


class PiperVisionEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"]}

    def __init__(self, seed=None, render=True):
        super().__init__()
        self.rng = np.random.default_rng(seed)
        self.m = _load_model()
        self.d = mujoco.MjData(self.m)
        self.do_render = render

        e = V.ENV
        suf = "" if e["arm"] == "left" else "_R"

        self.arm_joints = [f"joint{i}{suf}" for i in range(1, 7)]
        self.grip_joint = f"gripper{suf}"
        self.joints = self.arm_joints + [self.grip_joint]
        self.n_act = 7

        self.j_qpos = np.array([self.m.jnt_qposadr[self.m.joint(j).id] for j in self.joints])
        self.j_dof = np.array([self.m.jnt_dofadr[self.m.joint(j).id] for j in self.joints])
        self.j_lo = np.array([self.m.jnt_range[self.m.joint(j).id][0] for j in self.joints])
        self.j_hi = np.array([self.m.jnt_range[self.m.joint(j).id][1] for j in self.joints])
        self.act_ids = np.array([self.m.actuator(f"act_{j}").id for j in self.joints])

        self._right = (suf == "_R")
        other = "_R" if suf == "" else ""
        self.o_joints = [f"joint{i}{other}" for i in range(1, 7)] + [f"gripper{other}"]
        self.o_qpos = np.array([self.m.jnt_qposadr[self.m.joint(j).id] for j in self.o_joints])
        self.o_act = np.array([self.m.actuator(f"act_{j}").id for j in self.o_joints])

        self.ee_bodies = [self.m.body(f"gripper_link1{suf}").id,
                          self.m.body(f"gripper_link2{suf}").id]
        self.obj_body = self.m.body("target").id
        # 垫片 geom（盒子），用于定义 TCP
        self.pad_geoms = [g for g in range(self.m.ngeom)
                          if self.m.geom_bodyid[g] in self.ee_bodies
                          and self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]
        self.obj_qadr = self.m.jnt_qposadr[self.m.joint("target_free").id]
        self.l6 = self.m.body(f"link6{suf}").id

        # 夹爪闭合轴 = link6 的 x 轴 (实测)
        self.ee_geoms = {g for g in range(self.m.ngeom)
                         if self.m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                         and self.m.body(f"gripper_link1{suf}").name
                         == (mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY,
                                               self.m.geom_bodyid[g]) or "")}
        for b in (f"gripper_link1{suf}", f"gripper_link2{suf}"):
            bid = self.m.body(b).id
            self.ee_geoms |= {g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == bid}
        self.obj_geom = next(g for g in range(self.m.ngeom) if self.m.geom_bodyid[g] == self.obj_body)
        self.ground_geoms = {g for g in range(self.m.ngeom)
                             if self.m.geom_bodyid[g] == 0
                             or "table" in (mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_BODY,
                                                              self.m.geom_bodyid[g]) or "")}

        self.timestep = float(self.m.opt.timestep)
        self.n_sub = max(1, int(round(1.0 / (e["control_hz"] * self.timestep))))
        self.max_steps = int(round(e["episode_s"] * e["control_hz"]))
        self.scale = np.array([e["scale_j1_3"]] * 3 + [e["scale_j4_6"]] * 3
                              + [e["scale_gripper"]])

        self.q_default = np.zeros(self.n_act)
        self.q_cmd = self.q_default.copy()      # 累积指令 (不是锚定实测值)
        self.target = np.array(e["target"], dtype=np.float64)
        self.prev_action = np.zeros(self.n_act)
        self.steps = 0
        self._applied = np.zeros(self.n_act)
        self.table_z = 0.38

        # IK 用（课程学习：把手臂摆到物块上方）
        self._jp = np.zeros((3, self.m.nv))
        self._jr = np.zeros((3, self.m.nv))

        self._apply_contact()

        # 空间
        c = V.CAMERA
        self.cam_w, self.cam_h = c["width"], c["height"]
        self.n_stack = c["frame_stack"]
        self.frames = np.zeros((self.n_stack, self.cam_h, self.cam_w, 3), dtype=np.uint8)
        self.renderer = None
        self.cam_id = self.m.camera(c["name"]).id
        if self.do_render:
            self.renderer = _get_renderer(self.m, self.cam_h, self.cam_w)

        n_actor = 7 + 7 + 7
        n_critic = n_actor + 3 + 3 + 3 + 1
        self.observation_space = spaces.Dict({
            "actor": spaces.Box(-np.inf, np.inf, (n_actor,), np.float32),
            "critic": spaces.Box(-np.inf, np.inf, (n_critic,), np.float32),
            "camera": spaces.Box(0, 255, (self.n_stack * 3, self.cam_h, self.cam_w), np.uint8),
        })
        self.action_space = spaces.Box(-1, 1, (self.n_act,), np.float32)

    # ---------------------------------------------------------------- 内部
    def _apply_contact(self):
        if not V.CONTACT.get("enabled"):
            return
        sr, si = V.CONTACT["solref"], V.CONTACT["solimp"]
        for g in list(self.ee_geoms) + [self.obj_geom]:
            self.m.geom_solref[g][0] = sr
            self.m.geom_solimp[g][:3] = si

    def _tool_down_R(self):
        """目标姿态: 工具轴竖直向下, 闭合轴沿世界 y (垂直圆柱轴)"""
        z = np.array([0.0, 0.0, -1.0])
        x = np.array([0.0, 1.0, 0.0])
        x = x - z * (z @ x)
        x /= np.linalg.norm(x)
        return np.column_stack([x, np.cross(z, x), z])

    def _ik(self, p_target, R_target, q0, iters=120, lam=0.03, w=0.5):
        """阻尼最小二乘 IK, 以垫片质心为 TCP。失败时返回 None。"""
        q = np.asarray(q0, dtype=np.float64).copy()
        d = self.d
        qpos_bak = d.qpos.copy()
        qvel_bak = d.qvel.copy()
        for _ in range(iters):
            d.qpos[self.j_qpos[:6]] = q
            mujoco.mj_forward(self.m, d)
            c = self._ee_pos()
            Rn = d.xmat[self.l6].reshape(3, 3)
            ep = p_target - c
            Re = R_target @ Rn.T
            ang = np.arccos(np.clip((np.trace(Re) - 1.0) / 2.0, -1.0, 1.0))
            if ang < 1e-7:
                eo = np.zeros(3)
            else:
                eo = ang / (2.0 * np.sin(ang)) * np.array(
                    [Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
            if np.linalg.norm(ep) < 2e-3 and np.linalg.norm(eo) < 0.05:
                d.qpos[:] = qpos_bak
                d.qvel[:] = qvel_bak
                mujoco.mj_forward(self.m, d)
                return q
            mujoco.mj_jacBody(self.m, d, self._jp, self._jr, self.l6)
            dadr = self.j_dof[:6]
            J = np.vstack([
                self._jp[:3, dadr] - self._skew(c - d.xpos[self.l6]) @ self._jr[:3, dadr],
                w * self._jr[:3, dadr],
            ])
            err = np.concatenate([ep, w * eo])
            dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
            q = np.clip(q + np.clip(dq, -0.12, 0.12), self.j_lo[:6], self.j_hi[:6])
        ok = np.linalg.norm(p_target - self._ee_pos()) < 0.02
        d.qpos[:] = qpos_bak
        d.qvel[:] = qvel_bak
        mujoco.mj_forward(self.m, d)
        return q if ok else None

    @staticmethod
    def _skew(v):
        return np.array([[0.0, -v[2], v[1]],
                         [v[2], 0.0, -v[0]],
                         [-v[1], v[0], 0.0]])

    def _set_gripper(self, opening):
        """直接设置夹爪三个关节（满足 equality）"""
        o = float(np.clip(opening, 0.0, 0.10))
        self.d.qpos[self.j_qpos[6]] = o
        j1 = self.m.jnt_qposadr[self.m.joint(f"gripper_joint1{'R' if self._right else ''}").id]
        j2 = self.m.jnt_qposadr[self.m.joint(f"gripper_joint2{'R' if self._right else ''}").id]
        self.d.qpos[j1] = 0.5 * o
        self.d.qpos[j2] = -0.5 * o

    def _ee_pos(self):
        """TCP = 垫片质心（不是两指 body 中点，两者差 36 mm）。"""
        if getattr(self, "pad_geoms", None):
            return np.mean([self.d.geom_xpos[g] for g in self.pad_geoms], axis=0)
        return 0.5 * (self.d.xpos[self.ee_bodies[0]] + self.d.xpos[self.ee_bodies[1]])

    def _closing_axis(self):
        """夹爪闭合轴 = link6 的 x 轴 (世界系)"""
        return self.d.xmat[self.l6].reshape(3, 3)[:, 0]

    def _obj_axis(self):
        """圆柱轴向 = 物块 body 的 x 轴 (几何体绕 z 转 90° 后轴向沿 x)"""
        R = self.d.xmat[self.obj_body].reshape(3, 3)
        return R[:, 0]

    def _place_object(self):
        e = V.ENV
        x = self.rng.uniform(*e["obj_x"])
        y = self.rng.uniform(*e["obj_y"])
        yaw = self.rng.uniform(*e["obj_yaw"])
        r = float(self.m.geom_size[self.obj_geom][0])
        self.d.qpos[self.obj_qadr + 0] = x
        self.d.qpos[self.obj_qadr + 1] = y
        self.d.qpos[self.obj_qadr + 2] = self.table_z + r
        self.d.qpos[self.obj_qadr + 3:self.obj_qadr + 7] = [
            np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]

    def _render_frame(self):
        self.renderer.update_scene(self.d, camera=self.cam_id)
        return self.renderer.render().copy()

    def _obs(self):
        q = self.d.qpos[self.j_qpos]
        qd = self.d.qvel[self.j_dof]
        ee = self._ee_pos()
        obj = self.d.xpos[self.obj_body]
        axis = self._obj_axis()

        base = np.concatenate([
            q - self.q_default,
            qd,
            self.prev_action,
        ])
        critic = np.concatenate([
            base,
            obj - ee,
            self.target - obj,
            axis,
            [obj[2] - self.table_z],
        ])
        cam = self.frames.transpose(0, 3, 1, 2).reshape(-1, self.cam_h, self.cam_w)
        return {
            "actor": base.astype(np.float32),
            "critic": critic.astype(np.float32),
            "camera": cam.astype(np.uint8),
        }

    def _push_frame(self, img):
        self.frames = np.roll(self.frames, -1, axis=0)
        self.frames[-1] = img

    def _reward(self):
        r = V.REWARD
        ee = self._ee_pos()
        obj = self.d.xpos[self.obj_body].copy()
        q = self.d.qpos[self.j_qpos]
        qd = self.d.qvel[self.j_dof]

        rew = r["w_lift"] * Rw.staged_position_reward(
            ee, obj, self.target, r["reaching_std"], r["bringing_std"])
        rew += r["w_precise"] * Rw.bring_object_reward(obj, self.target, r["precise_std"])
        # 高度奖励门控: 必须靠近目标才给分, 否则策略会"原地举起"而不搬运
        d_goal = float(np.linalg.norm(self.target - obj))
        gate = float(np.exp(-(d_goal / r.get("height_gate_std", 0.15)) ** 2))
        rew += (r["w_height"] * gate
                * Rw.object_lift_reward(obj, self.table_z, r["height_range"]))
        # 对齐: |cos(闭合轴, 圆柱轴)| 越小越好
        align = abs(float(self._closing_axis() @ self._obj_axis()))
        rew -= r["w_align"] * align
        # 姿态: 工具轴朝下 (从上方扣住)
        tool = self.d.xmat[self.l6].reshape(3, 3)[:, 2]
        rew += r["w_orient"] * float(np.clip(-tool[2], -1.0, 1.0))
        # 抓取: 两指都接触物块 + 夹爪已闭合
        nl, nr = self._finger_contacts()
        gap = float(self.d.qpos[self.j_qpos[6]])
        h = obj[2] - self.table_z          # 物块离桌高度
        # 必须"夹住且已经抬起"才给, 否则策略会贴着物块刷分
        if (nl > 0 and nr > 0 and gap < r.get("grasp_close_max", 0.075)
                and h > r.get("grasp_min_height", 0.03)):
            # 按抬升高度线性给分: 抬到 grasp_full_height 才拿满,
            # 否则策略会在 3~5 cm 停住吃满抓取奖励
            h0 = r.get("grasp_min_height", 0.03)
            h1 = r.get("grasp_full_height", 0.11)
            t = float(np.clip((h - h0) / max(h1 - h0, 1e-6), 0.0, 1.0))
            rew += r["w_grasp"] * t
        rew += r["w_action_rate"] * Rw.action_rate_penalty(self.prev_action, self._applied)
        rew += r["w_vel_hinge"] * Rw.joint_velocity_hinge(qd, r["vel_max"])
        rew += r["w_joint_limits"] * Rw.joint_position_limit_penalty(q, self.j_lo, self.j_hi)
        return float(rew)

    def _finger_contacts(self):
        """返回 (左指接触数, 右指接触数) —— 仅统计与物块的接触"""
        b1 = self.ee_bodies[0]
        b2 = self.ee_bodies[1]
        n1 = n2 = 0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if g1 == self.obj_geom:
                other = g2
            elif g2 == self.obj_geom:
                other = g1
            else:
                continue
            if other in self.ee_geoms:
                b = self.m.geom_bodyid[other]
                if b == b1:
                    n1 += 1
                elif b == b2:
                    n2 += 1
        return n1, n2

    def _contacts_force(self):
        f = np.zeros(6)
        total = 0.0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if ((g1 in self.ee_geoms and g2 in self.ground_geoms) or
                    (g2 in self.ee_geoms and g1 in self.ground_geoms)):
                mujoco.mj_contactForce(self.m, self.d, i, f)
                total += float(np.linalg.norm(f[:3]))
        return total

    # ---------------------------------------------------------------- 接口
    def reset(self, *, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[self.o_qpos] = 0.0
        self.d.ctrl[self.o_act] = 0.0
        self._place_object()
        self.d.qvel[:] = 0.0
        mujoco.mj_forward(self.m, self.d)

        # ---------- 课程: 按阶段设置目标点 ----------
        e = V.ENV
        stage = int(e.get("stage", 3))
        obj0 = self.d.xpos[self.obj_body].copy()
        cfg_s = e.get("stage_targets", {}).get(stage, {})
        if "fixed" in cfg_s:
            self.target = np.array(cfg_s["fixed"], dtype=np.float64)
        else:
            off = np.array(cfg_s.get("offset", (0.0, 0.0, 0.12)))
            self.target = obj0 + off

        # ---------- 课程学习: 把手臂摆到物块上方, 工具朝下 ----------
        q0 = self.q_default.copy()
        if e.get("curriculum_start", 0.0) > 0.0:
            obj = self.d.xpos[self.obj_body].copy()
            p_pre = obj + np.array([0.0, 0.0, e.get("pre_grasp_height", 0.12)])
            q_ik = self._ik(p_pre, self._tool_down_R(), self.q_default[:6])
            if q_ik is not None:
                jit = e.get("pre_grasp_jitter", 0.0)
                q0[:6] = np.clip(q_ik + self.rng.normal(0.0, jit, 6),
                                 self.j_lo[:6], self.j_hi[:6])
        self.d.qpos[self.j_qpos[:6]] = q0[:6]
        self.q_cmd = np.concatenate([q0[:6], [0.085]])
        self._set_gripper(0.085)
        self.d.ctrl[self.act_ids[:6]] = q0[:6]
        self.d.ctrl[self.act_ids[6]] = 0.085
        self.d.qvel[:] = 0.0
        mujoco.mj_forward(self.m, self.d)

        self.prev_action = np.zeros(self.n_act)
        self._applied = np.zeros(self.n_act)
        self.steps = 0

        if self.do_render:
            img = self._render_frame()
            for _ in range(self.n_stack):
                self._push_frame(img)
        return self._obs(), {}

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        # 累积指令: a=0 时保持上一步的指令, 手会抵抗重力 (若锚定实测值则每步都漏, 会持续下坠)
        self.q_cmd = np.clip(self.q_cmd + self.scale * a, self.j_lo, self.j_hi)
        self.d.ctrl[self.act_ids] = self.q_cmd
        self.d.ctrl[self.o_act] = 0.0

        gc = V.ENV.get("gravity_comp", False)
        for _ in range(self.n_sub):
            if gc:
                self.d.qfrc_applied[:] = 0.0
                self.d.qfrc_applied[self.j_dof[:6]] = self.d.qfrc_bias[self.j_dof[:6]]
            mujoco.mj_step(self.m, self.d)

        self._applied = a
        rew = self._reward()
        self.steps += 1

        if self.do_render:
            self._push_frame(self._render_frame())

        obj = self.d.xpos[self.obj_body]
        dist = float(np.linalg.norm(obj - self.target))
        success = dist < V.REWARD["success_dist"]
        force = self._contacts_force()
        crashed = force > V.ENV["ee_ground_force"]
        terminated = bool(success or crashed)
        truncated = bool(self.steps >= self.max_steps)

        self.prev_action = a
        info = {"success": success, "dist": dist, "force": force}
        return self._obs(), rew, terminated, truncated, info

    def close(self):
        # renderer 是进程内共享的, 不在这里销毁 (否则会破坏其他环境)
        self.renderer = None
