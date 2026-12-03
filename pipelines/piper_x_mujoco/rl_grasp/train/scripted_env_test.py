# -*- coding: utf-8 -*-
"""用动作接口执行脚本抓取（正确版：每步都重算动作，到位后保持）。"""
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))

import numpy as np

from envs.vision_env import PiperVisionEnv


def servo_to(env, q_target, grip, max_steps=120, tol=0.01, settle=15):
    """用动作接口把关节送到 q_target，然后保持 settle 步"""
    ok = False
    for t in range(max_steps):
        q_now = env.d.qpos[env.j_qpos[:6]].copy()
        err = q_target[:6] - q_now
        a = np.zeros(7)
        a[:6] = np.clip(err / env.scale[:6], -1.0, 1.0)
        a[6] = np.clip((grip - env.d.qpos[env.j_qpos[6]]) / env.scale[6], -1.0, 1.0)
        obs, r, term, trunc, info = env.step(a)
        if term:
            return False, "terminated", t
        if np.max(np.abs(err)) < tol:
            ok = True
            break
    for _ in range(settle):
        env.step(np.zeros(7))
    return ok, "ok", t


def main():
    env = PiperVisionEnv(seed=0)
    obs, _ = env.reset(seed=0)
    obj = env.d.xpos[env.obj_body].copy()
    print(f"物块 {np.round(obj,4)}")
    print(f"初始 TCP {np.round(env._ee_pos(),4)}")
    R = env._tool_down_R()

    # 1) 下降到物块中心
    q_g = env._ik(obj, R, env.d.qpos[env.j_qpos[:6]])
    print("抓取 IK:", "成功" if q_g is not None else "失败")
    if q_g is None:
        return
    ok, why, t = servo_to(env, np.concatenate([q_g, [0.085]]), 0.085)
    tcp = env._ee_pos()
    print(f"  下降: {why} ({t} 步)  TCP {np.round(tcp,4)}"
          f"  z 误差 {(tcp[2]-obj[2])*1000:+.1f} mm  接触 {env._finger_contacts()}")

    # 2) 闭合
    for _ in range(30):
        a = np.zeros(7)
        a[6] = -1.0
        obs, r, term, trunc, info = env.step(a)
        if term:
            print(f"  闭合时终止 (力 {env._contacts_force():.1f} N)")
            break
    print(f"  闭合: 夹爪 {env.d.qpos[env.j_qpos[6]]*1000:.1f} mm"
          f"  接触 {env._finger_contacts()}"
          f"  抬升 {(env.d.xpos[env.obj_body][2]-obj[2])*1000:+.1f} mm")

    # 3) 抬起
    q_l = env._ik(obj + np.array([0, 0, 0.12]), R, env.d.qpos[env.j_qpos[:6]])
    if q_l is not None:
        ok, why, t = servo_to(env, np.concatenate([q_l, [0.0]]), 0.0)
        print(f"  抬起: {why} ({t} 步)"
              f"  物块 {(env.d.xpos[env.obj_body][2]-obj[2])*1000:+.1f} mm")
    print(f"  成功 {info['success']}  到目标 {info['dist']*100:.1f} cm")


if __name__ == "__main__":
    main()
