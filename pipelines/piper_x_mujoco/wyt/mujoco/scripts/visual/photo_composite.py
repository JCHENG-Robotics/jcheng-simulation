"""把真机照片合成进仿真渲染：背景 + 桌面用照片，机械臂/物块用仿真。

原理：相机固定 + 桌面/背景是静止的 → 照片与渲染在像素级同源。
做法：把"背景类"geom（桌面、背景板、地面）临时染成纯色、去贴图，渲一帧得到掩码；
      再用照片同位置像素替换掩码像素，其余保留仿真渲染。

用法: python scripts/photo_composite.py /tmp/posecheck/clean.png [out.png]
"""
import os
import sys

import cv2
import numpy as np
import mujoco

os.environ.setdefault("MUJOCO_GL", "egl")
P = os.path.expanduser("~/wyt/piper_kit/mujoco")
BG_GEOMS = {"table_top", "bg_geom", "floor"}
BG_MATS = {"table_mat", "mat_bg", "grid"}


def main():
    photo_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/posecheck/clean.png"
    out_path = sys.argv[2] if len(sys.argv) > 2 else "/tmp/composite.png"
    photo = cv2.imread(photo_path)
    H, W = photo.shape[:2]

    m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    mujoco.mj_forward(m, d)

    # 记录需要临时改的材质
    saved = {}
    for g in range(m.ngeom):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
        mid = int(m.geom_matid[g])
        if name in BG_GEOMS or (mid >= 0 and mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MATERIAL, mid) in BG_MATS):
            if mid >= 0 and mid not in saved:
                saved[mid] = (m.mat_texid[mid].copy(), m.mat_rgba[mid].copy())
            m.geom_rgba[g] = [0, 1, 0, 1]
            m.geom_matid[g] = -1
    for mid, (texid, rgba) in saved.items():
        m.mat_texid[mid] = -1

    ren = mujoco.Renderer(m, H, W)
    cid = m.camera("main_cam").id
    ren.update_scene(d, camera=cid)
    mask_img = ren.render().copy()

    # 恢复
    for mid, (texid, rgba) in saved.items():
        m.mat_texid[mid] = texid
        m.mat_rgba[mid] = rgba
    for g in range(m.ngeom):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
        mid = int(m.geom_matid[g])
        if name in BG_GEOMS or (mid >= 0 and mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MATERIAL, mid) in BG_MATS):
            m.geom_matid[g] = mid if mid >= 0 else -1
    # geom_matid 已被清零，用名字重新绑定回原材质
    for g in range(m.ngeom):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)
        if name == "table_top":
            m.geom_matid[g] = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, "table_mat")
        elif name == "bg_geom":
            m.geom_matid[g] = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, "mat_bg")
        elif name == "floor":
            m.geom_matid[g] = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, "grid")

    ren.update_scene(d, camera=cid)
    sim = ren.render().copy()
    ren.close()

    mask = (mask_img[..., 1] > 200) & (mask_img[..., 0] < 80) & (mask_img[..., 2] < 80)
    print(f"背景/桌面像素 {int(mask.sum())} ({mask.mean()*100:.1f}%)")
    out = sim.copy()
    out[mask] = photo[mask]
    cv2.imwrite(out_path, out)
    print(f"合成图 -> {out_path}")


if __name__ == "__main__":
    main()
