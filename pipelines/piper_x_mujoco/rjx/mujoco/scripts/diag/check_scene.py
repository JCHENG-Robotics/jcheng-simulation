#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""打印场景/模型概要: body / joint / actuator / camera / 质量。"""
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, 'scenes')):
    PROJECT = os.path.dirname(PROJECT)


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(PROJECT, "scenes", "table_grasp.xml")
    m = mujoco.MjModel.from_xml_path(path)
    print(f"文件: {path}")
    print(f"nbody={m.nbody}  njnt={m.njnt}  nu={m.nu}  neq={m.neq}  ncam={m.ncam}  nq={m.nq}")

    def names(obj, n):
        return [mujoco.mj_id2name(m, obj, i) for i in range(n)]

    print("执行器:", names(mujoco.mjtObj.mjOBJ_ACTUATOR, m.nu))
    print("相机  :", names(mujoco.mjtObj.mjOBJ_CAMERA, m.ncam))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    # 云台底座与垫块是否对齐(用真实顶点, geom_aabb 对 mesh 不可靠)
    sib = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "gimbal_stand")
    if sib >= 0:
        sc = np.zeros(3)
        for gi in range(m.ngeom):
            if m.geom_bodyid[gi] == sib:
                sc = d.geom_xpos[gi].copy()
                st = sc[2] + m.geom_size[gi][2]
                break
        pts = []
        for gi in range(m.ngeom):
            bn = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[gi]) or ""
            if not bn.startswith("gz_") or m.geom_type[gi] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mid = m.geom_dataid[gi]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]].astype(float)
            pts.append(v @ d.geom_xmat[gi].reshape(3, 3).T + d.geom_xpos[gi])
        if pts:
            pts = np.vstack(pts)
            lo, hi = pts.min(0), pts.max(0)
            print(f"云台最低点 z={lo[2]:.4f}  垫块顶面 z={st:.4f}  差 {(lo[2]-st)*1000:+.1f} mm")
            print(f"水平对中偏差 {np.linalg.norm(((lo+hi)/2 - sc)[:2])*1000:.1f} mm")

    for i in range(m.ncam):
        n = names(mujoco.mjtObj.mjOBJ_CAMERA, m.ncam)[i]
        print(f"  {n:<16} pos={d.cam_xpos[i].round(3)} 光轴={(-d.cam_xmat[i].reshape(3,3)[:,2]).round(3)}")


if __name__ == "__main__":
    main()
