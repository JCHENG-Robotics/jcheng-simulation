"""双臂 IK 基础模块（数值雅可比 + 阻尼最小二乘）。

只依赖 MuJoCo，不修改场景文件。TCP 定义：
    位置 = gripper_link1/2 原点中点（两指间隙中心）
    朝向 = link6 的旋转矩阵，约定 z 轴 = 接近方向（指尖方向的反向）
"""
from __future__ import annotations

import numpy as np


class Arm:
    def __init__(self, m, d, side: str = "R"):
        self.m, self.d = m, d
        self.suffix = "_R" if side == "R" else ""
        self.jids = [m.joint(f"joint{i}{self.suffix}").id for i in range(1, 7)]
        self.qadr = np.array([m.jnt_qposadr[j] for j in self.jids])
        self.dofadr = np.array([m.jnt_dofadr[j] for j in self.jids])
        self.lo = np.array([m.jnt_range[j][0] for j in self.jids])
        self.hi = np.array([m.jnt_range[j][1] for j in self.jids])
        self.b1 = m.body(f"gripper_link1{self.suffix}").id
        self.b2 = m.body(f"gripper_link2{self.suffix}").id
        self.b6 = m.body(f"link6{self.suffix}").id

    # ---------------- 正运动学 ----------------
    def tcp(self) -> tuple[np.ndarray, np.ndarray]:
        d = self.d
        p = 0.5 * (d.xpos[self.b1] + d.xpos[self.b2])
        R = d.xmat[self.b6].reshape(3, 3).copy()
        return p, R

    def q(self) -> np.ndarray:
        return self.d.qpos[self.qadr].copy()

    def set_q(self, q: np.ndarray):
        self.d.qpos[self.qadr] = q
        # 手指跟随夹爪等式：直接同步 finger 关节避免约束拉扯
        import mujoco
        mujoco.mj_forward(self.m, self.d)

    # ---------------- 位姿误差 ----------------
    @staticmethod
    def rot_err(R_cur: np.ndarray, R_des: np.ndarray) -> np.ndarray:
        Re = R_des @ R_cur.T
        ang = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
        if ang < 1e-8:
            return np.zeros(3)
        ax = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
        return ax / (2 * np.sin(ang)) * ang

    def pose_err(self, p_des, R_des) -> np.ndarray:
        p, R = self.tcp()
        return np.concatenate([p_des - p, self.rot_err(R, R_des)])

    # ---------------- 数值雅可比 ----------------
    def jac(self, eps: float = 1e-4) -> np.ndarray:
        q0 = self.q()
        p0, R0 = self.tcp()
        J = np.zeros((6, 6))
        for k in range(6):
            q = q0.copy()
            q[k] += eps
            self.set_q(q)
            p1, R1 = self.tcp()
            J[:3, k] = (p1 - p0) / eps
            J[3:, k] = self.rot_err(R0, R1) / eps   # 当前->扰动 的旋转
        self.set_q(q0)
        return J

    # ---------------- IK ----------------
    def ik(self, p_des, R_des, iters: int = 60, lam: float = 0.05,
           tol_p: float = 0.002, tol_r: float = 0.02) -> tuple[bool, float, float]:
        for _ in range(iters):
            e = self.pose_err(p_des, R_des)
            ep, er = np.linalg.norm(e[:3]), np.linalg.norm(e[3:])
            if ep < tol_p and er < tol_r:
                return True, ep, er
            J = self.jac()
            dq = J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(6), e)
            dq = np.clip(dq, -0.15, 0.15)
            self.set_q(np.clip(self.q() + dq, self.lo, self.hi))
        e = self.pose_err(p_des, R_des)
        return False, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))
