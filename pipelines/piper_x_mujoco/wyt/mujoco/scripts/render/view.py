import os as _os, sys as _sys  # _ADDED_SCRIPTS_PATH
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 MuJoCo simulate 窗口中打开模型 / 场景。

用法:
    conda activate mujoco
    python scripts/view.py              # 手臂      (models/piper_x.xml)
    python scripts/view.py --gripper    # 手臂+夹爪 (models/piper_x_gripper.xml)
    python scripts/view.py --scene      # 桌子场景  (scenes/table_grasp.xml)
    python scripts/view.py --headless   # 只做加载自检

窗口行为:
    用的是 mujoco.viewer.launch()(非被动模式), 物理由 C++ 线程自己步进,
    所以左侧面板的 Pause / Run / Reset / Reload 都可以点。
    Reload 会调用 loader 重新从磁盘读取 XML(改完 parts/*.xml 直接按即可)。
"""
import argparse
import os
import sys

import mujoco
import mujoco.viewer
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, 'scenes')):
    PROJECT = os.path.dirname(PROJECT)
sys.path.insert(0, os.path.join(PROJECT, "config"))

import sim_config  # noqa: E402
from common import set_pose  # noqa: E402

# 初始姿态来自 sim_config.py(当前全 0)
POSE_ARM = list(sim_config.SIM["pose"]["arm"])
POSE_GRIP = float(sim_config.SIM["pose"]["gripper_mm"])


def load(xml: str):
    """加载 XML 并套用初始姿态, 返回 (model, data)。"""
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    set_pose(m, d, POSE_ARM, POSE_GRIP / 1000.0)
    mujoco.mj_forward(m, d)
    return m, d


def print_info(xml, m, d):
    print(f"model     : {xml}")
    print(f"bodies    : {m.nbody}, joints: {m.njnt}, actuators: {m.nu}, equality: {m.neq}")
    print(f"total mass: {m.body_subtreemass[0]:.3f} kg")
    try:
        print(f"link6 pos : {np.round(d.xpos[m.body('link6').id], 4)}")
    except Exception:
        pass
    try:
        a = d.xpos[m.body("gripper_link1").id]
        b = d.xpos[m.body("gripper_link2").id]
        print(f"指间距    : {np.linalg.norm(a - b) * 1000:.1f} mm")
    except Exception:
        pass


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gripper", action="store_true", help="使用带夹爪的模型")
    ap.add_argument("--scene", action="store_true", help="打开桌子+目标物场景")
    ap.add_argument("--headless", action="store_true", help="不打开窗口")
    ap.add_argument("--xml", default=None, help="直接指定场景 XML (优先于 --scene)")
    args = ap.parse_args()

    if args.xml:
        xml = os.path.abspath(args.xml)
    elif args.scene:
        xml = os.path.join(PROJECT, "scenes", sim_config.SIM["scene"]["name"] + ".xml")
    elif args.gripper:
        xml = os.path.join(PROJECT, "models", "piper_x_gripper.xml")
    else:
        xml = os.path.join(PROJECT, "models", "piper_x.xml")

    m, d = load(xml)
    print_info(xml, m, d)

    if args.headless:
        print("headless 模式: 模型加载/前向运动学正常, 未打开窗口")
        return 0

    print("打开窗口 ... (Pause/Run/Reset/Reload 均可点, Esc 关闭)")
    # 只给 loader(不能同时给 model): 打开时和按 Reload 时都走它,
    # 每次都会重新读磁盘上的 XML 并重新套用初始姿态
    mujoco.viewer.launch(loader=lambda: load(xml))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
