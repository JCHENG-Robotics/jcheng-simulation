#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PiPER-X 双臂抓取环境的仿真侧适配层（零样本评测用最小实现）。

左右臂映射（重要）
------------------
数据集标签与物理左右手相反：
    数据集 L_j1..L_grip  ->  仿真「_R 后缀」臂（画面右侧，物理右手，负责抓取）
    数据集 R_j1..R_grip  ->  仿真「无后缀」臂（画面左侧，物理左手，负责接收）
依据：数据第 280 帧右手在桌面抓取；交换映射后左右姿态与真机图像一致。

数值单位（与数据集完全一致）
--------------------------
关节角 = 占行程百分比 [-100, 100]；夹爪 = 开度百分比 [0, 100]
控制频率 30 Hz，每步推进 33 个物理步（1 ms）。
"""
from __future__ import annotations

import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE) if os.path.basename(HERE) == "envs" else HERE
sys.path.insert(0, os.path.join(PROJECT, "config"))
import sim_config as sc  # noqa: E402

# 数据集百分比 <-> 角度 的换算表, 必须与录制插件一致 (不是 URDF 关节范围):
#   lerobot_robot_piper piper_follower.py MotorCalibration (2026-11-19 10:55 起 J4/J5 = ±89)
# 2026-11-19 前 J4 ±100 / J5 ±65 录的旧数据不能直接用这张表。
LIMITS_DEG = [(-150.0, 150.0), (0.0, 180.0), (-170.0, 0.0),
              (-89.0, 89.0), (-89.0, 89.0), (-120.0, 120.0)]

GRIPPER_MAX_M = 0.0995   # lerobot_piper_local GRIPPER_RANGE_MAX = 99500 (主从统一, 2026-11-19 起)
CTRL_HZ = 30.0
TASK_TEXT = "整理桌面"

# 数据集相机 -> 仿真相机（交换后：数据 left_wrist 来自 _R 臂）
CAMERA_KEYS = (("top", "main_cam"),
               ("left_wrist", "wrist_cam"),
               ("right_wrist", "wrist_cam_R"))

# 数据集第 0 帧（双臂就位）—— 直接取自
# dataset/piper_20261119_133901  episode 0, frame 0 的 observation.state
# （旧值来自更早的数据集，j5/j6 差 15~18°，j4 最多差 25°）
HOME_STATE = np.array([
    0.97, -100.0, 100.0, 23.826, 2.903, -2.668, 0.201,
    -3.469, -100.0, 99.435, 16.501, -5.293, 2.46, 0.302,
], dtype=np.float64)

# 数据里物块位置（由数据抓取帧 FK 反推）
OBJ_XY_DATA = (0.994, -0.195)

# 数据集 7 维 -> 仿真执行器 7 维的映射（交换左右）
# 数据集 L(0..6) -> 执行器 7..13 ；数据集 R(7..13) -> 执行器 0..6
DATASET_TO_ACT = np.r_[np.arange(7, 14), np.arange(0, 7)]


def pct_to_rad(v, lo, hi):
    return np.radians(lo + (v + 100.0) / 200.0 * (hi - lo))


def rad_to_pct(r, lo, hi):
    return (np.degrees(r) - lo) / (hi - lo) * 200.0 - 100.0


def state_to_ctrl(state14):
    """数据集顺序的 14 维百分比 -> 执行器顺序（关节弧度 + 夹爪米）"""
    act = np.zeros(14, dtype=np.float64)
    for arm in (0, 7):
        for j, (lo, hi) in enumerate(LIMITS_DEG):
            act[arm + j] = pct_to_rad(state14[arm + j], lo, hi)
        act[arm + 6] = np.clip(state14[arm + 6] / 100.0 * GRIPPER_MAX_M, 0.0, GRIPPER_MAX_M)
    return _remap(act)


def _remap(act_dataset_order):
    """把"数据集顺序"的 14 维执行器值重排成"仿真执行器顺序"。

    DATASET_TO_ACT[i] = j 表示 数据集第 i 维 去仿真执行器第 j 维。
    仿真执行器: 0..6 = 无后缀臂(物理左手), 7..13 = _R 臂(物理右手)
    """
    out = np.zeros(14, dtype=np.float64)
    for i in range(14):
        out[DATASET_TO_ACT[i]] = act_dataset_order[i]
    return out


class GraspEnv:
    def __init__(self, render_size=(640, 480), ctrl_hz=CTRL_HZ, settle_steps=200):
        xml = os.path.join(PROJECT, "scenes", sc.SIM["scene"]["name"] + ".xml")
        import os as _os
        if _os.environ.get("SCENE"):
            xml = _os.path.join(PROJECT, "scenes", _os.environ["SCENE"])
            print(f"[grasp_env] 使用场景 {_os.environ['SCENE']}")
        self.m = mujoco.MjModel.from_xml_path(xml)
        self.d = mujoco.MjData(self.m)
        self.w, self.h = render_size
        self.n_sub = max(1, int(round(1.0 / ctrl_hz / self.m.opt.timestep)))
        self.settle_steps = settle_steps
        self._renderer = None
        self.obj_body = self.m.body("target").id
        self.obj_z0 = None
        self.step_count = 0

    @property
    def renderer(self):
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.m, self.h, self.w)
        return self._renderer

    def render(self):
        out = {}
        r = self.renderer
        for key, cam in CAMERA_KEYS:
            r.update_scene(self.d, camera=self.m.camera(cam).id)
            out[key] = r.render().copy()
        return out

    def observe(self):
        # 按"数据集顺序"组装：0..6 = 数据L(_R臂)，7..13 = 数据R(无后缀臂)
        q = np.zeros(14, dtype=np.float64)
        for arm, suf in ((0, "_R"), (7, "")):
            for j, (lo, hi) in enumerate(LIMITS_DEG):
                q[arm + j] = rad_to_pct(
                    self.d.qpos[self.m.jnt_qposadr[self.m.joint(f"joint{j+1}{suf}").id]], lo, hi)
            q[arm + 6] = (self.d.qpos[self.m.jnt_qposadr[self.m.joint(f"gripper{suf}").id]]
                          / GRIPPER_MAX_M * 100.0)
        return {"images": self.render(), "state": q}

    def reset(self, home_state=None, obj_xy=None):
        home = HOME_STATE if home_state is None else np.asarray(home_state, dtype=np.float64)
        mujoco.mj_resetData(self.m, self.d)
        if obj_xy is not None:
            # 重要：target 是 freejoint 物体，位置存在 qpos 里；只改 m.body_pos 无效
            # （mj_resetData 已经把 qpos 重置成 qpos0，必须在之后写 qpos）
            adr = self.m.jnt_qposadr[self.m.joint("target_free").id]
            self.d.qpos[adr + 0] = obj_xy[0]
            self.d.qpos[adr + 1] = obj_xy[1]
            self.m.body_pos[self.obj_body][0] = obj_xy[0]
            self.m.body_pos[self.obj_body][1] = obj_xy[1]
            self.obj_xy = tuple(float(v) for v in obj_xy)
        else:
            self.obj_xy = None
        ctrl = state_to_ctrl(home)
        self.d.ctrl[:] = ctrl
        for j, (lo, hi) in enumerate(LIMITS_DEG):
            for suf, arm in (("", 0), ("_R", 7)):
                adr = self.m.jnt_qposadr[self.m.joint(f"joint{j+1}{suf}").id]
                self.d.qpos[adr] = ctrl[arm + j]
                self.d.qvel[self.m.jnt_dofadr[self.m.joint(f"joint{j+1}{suf}").id]] = 0.0
        for suf, arm in (("", 0), ("_R", 7)):
            adr = self.m.jnt_qposadr[self.m.joint(f"gripper{suf}").id]
            self.d.qpos[adr] = ctrl[arm + 6]
        mujoco.mj_forward(self.m, self.d)
        for _ in range(self.settle_steps):
            mujoco.mj_step(self.m, self.d)
        self.obj_z0 = float(self.d.xpos[self.obj_body][2])
        self.step_count = 0
        return self.observe()

    def step(self, action14):
        a = np.clip(np.asarray(action14, dtype=np.float64), -100.0, 100.0)
        self.d.ctrl[:] = state_to_ctrl(a)
        for _ in range(self.n_sub):
            mujoco.mj_step(self.m, self.d)
        self.step_count += 1
        obj = self.d.xpos[self.obj_body]
        return self.observe(), {
            "obj_pos": obj.copy(),
            "obj_lift": float(obj[2] - self.obj_z0),
            "success": bool(obj[2] - self.obj_z0 > 0.05),
            "step": self.step_count,
        }

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
