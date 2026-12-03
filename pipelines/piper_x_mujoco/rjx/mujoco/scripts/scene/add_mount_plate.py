#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把任务场景里的红框(goal_frame)换成实体的孔板固定板。

关键点: MuJoCo 加载这块 STL 后会把网格规整到它自己的坐标系, 实测(与本文件传入的
旋转无关)始终是
        网格局部 x = 9 mm   (厚度)
        网格局部 y = 93 mm
        网格局部 z = 135 mm
所以姿态靠 geom 的 quat 给: 把局部 x 转到世界 +z(平放), 局部 y(93) 对齐世界 x,
局部 z(135) 对齐世界 y —— 与红框的两条边平行。

落点用"读回包围盒再校正"的方式算: 放一次, 读 geom 的世界 AABB, 按 AABB 中心与底面对
到红框中心与桌面上表面, 再写回, 因此不依赖上面那套坐标推导是否分毫不差。

用法:
    python scripts/scene/add_mount_plate.py            # 默认处理两个任务场景
    python scripts/scene/add_mount_plate.py scenes/xxx.xml
"""
import os
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

PROJECT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PLATE_STL_REL = "assets/plate/kongban_plate.stl"
PLATE_STL_ABS = os.path.join(PROJECT, PLATE_STL_REL)
TABLE_Z = 0.380                      # 桌面上表面 (config/sim_config.py)
MATERIAL = "mat_mount_plate"
MATERIAL_RGBA = "0.06 0.06 0.07 1"   # 托盘改黑色
# 平放: 网格局部 x(厚度) -> 世界 z, 局部 y(93) -> 世界 x, 局部 z(135) -> 世界 y
PLATE_QUAT = "1 0 0 0"      # 实测: quat 为 identity 时就是平放 (93->x, 135->y, 厚度->z)
PLATE_W = 0.093     # 世界 x
PLATE_D = 0.135     # 世界 y


def _frame_rect(root):
    wb = root.find("worldbody")
    for b in wb.findall("body"):
        if b.get("name") != "goal_frame":
            continue
        xs, ys = [], []
        for g in b.findall("geom"):
            pos = [float(v) for v in g.get("pos").split()]
            size = [float(v) for v in g.get("size").split()]
            xs += [pos[0] - size[0], pos[0] + size[0]]
            ys += [pos[1] - size[1], pos[1] + size[1]]
        if xs:
            return min(xs), max(xs), min(ys), max(ys)
    return None


def _world_aabb(model, data, gid):
    """geom 局部 AABB (±geom_size) 经 geom 位姿变换后的世界 AABB。"""
    R = data.geom_xmat[gid].reshape(3, 3)
    s = model.geom_size[gid]
    corners = np.array([[sx * s[0], sy * s[1], sz * s[2]]
                        for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    world = corners @ R.T + data.geom_xpos[gid]
    return world.min(axis=0), world.max(axis=0)


def apply(xml_path):
    tree = ET.parse(xml_path)
    root = tree.getroot()
    wb = root.find("worldbody")
    asset = root.find("asset")

    rect = _frame_rect(root)
    if rect is None:
        print("  %s: 没有 goal_frame, 跳过" % os.path.basename(xml_path))
        return False
    x0, x1, y0, y1 = rect
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    for b in list(wb.findall("body")):
        if b.get("name") == "goal_frame":
            wb.remove(b)

    if not any(m.get("name") == "plate_kongban" for m in asset.findall("mesh")):
        ET.SubElement(asset, "mesh", {"name": "plate_kongban",
                                      "file": PLATE_STL_ABS,
                                      "scale": "0.001 0.001 0.001"})
    if not any(m.get("name") == MATERIAL for m in asset.findall("material")):
        ET.SubElement(asset, "material", {"name": MATERIAL, "rgba": MATERIAL_RGBA,
                                          "specular": "0.25", "shininess": "0.35"})

    body = None
    for b in wb.findall("body"):
        if b.get("name") == "kongban_plate":
            body = b
            break
    if body is None:
        body = ET.SubElement(wb, "body", {"name": "kongban_plate"})
        ET.SubElement(body, "geom", {
            "name": "kongban_plate_geom", "type": "mesh", "mesh": "plate_kongban",
            "material": MATERIAL, "contype": "1", "conaffinity": "1",
            "friction": "1.0 0.02 0.001", "condim": "3"})
    body.set("quat", PLATE_QUAT)
    body.set("pos", "%.4f %.4f %.4f" % (cx - PLATE_W / 2, cy - PLATE_D / 2, TABLE_Z))

    # 写一次, 读回 AABB, 按实测偏差校正位置
    ET.indent(tree, space="  ")
    tree.write(xml_path, encoding="utf-8", xml_declaration=True)
    for _ in range(3):
        m = mujoco.MjModel.from_xml_path(os.path.abspath(xml_path))
        d = mujoco.MjData(m)
        mujoco.mj_forward(m, d)
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "kongban_plate")
        gid = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bid][0]
        lo, hi = _world_aabb(m, d, gid)
        dx = cx - (lo[0] + hi[0]) / 2.0
        dy = cy - (lo[1] + hi[1]) / 2.0
        dz = TABLE_Z - lo[2]
        if abs(dx) < 5e-4 and abs(dy) < 5e-4 and abs(dz) < 5e-4:
            break
        pos = np.array([float(v) for v in body.get("pos").split()]) + [dx, dy, dz]
        body.set("pos", "%.4f %.4f %.4f" % tuple(pos))
        ET.indent(tree, space="  ")
        tree.write(xml_path, encoding="utf-8", xml_declaration=True)

    m = mujoco.MjModel.from_xml_path(os.path.abspath(xml_path))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "kongban_plate")
    gid = [g for g in range(m.ngeom) if m.geom_bodyid[g] == bid][0]
    lo, hi = _world_aabb(m, d, gid)
    print("  %-26s 红框 %.0fx%.0f mm -> 孔板 %.0fx%.0fx9 mm" % (
        os.path.basename(xml_path), (x1 - x0) * 1000, (y1 - y0) * 1000,
        (hi[0] - lo[0]) * 1000, (hi[1] - lo[1]) * 1000))
    print("      世界包围盒 x %.4f..%.4f  y %.4f..%.4f  z %.4f..%.4f (mm: %.0f x %.0f x %.0f)"
          % (lo[0], hi[0], lo[1], hi[1], lo[2], hi[2],
             (hi[0] - lo[0]) * 1000, (hi[1] - lo[1]) * 1000, (hi[2] - lo[2]) * 1000))
    print("      红框中心 (%.4f, %.4f), 板中心 (%.4f, %.4f), 底面 z=%.4f"
          % (cx, cy, (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]))
    return True


def main():
    if not os.path.isfile(PLATE_STL_ABS):
        raise SystemExit("缺少孔板 STL: " + PLATE_STL_ABS)
    targets = sys.argv[1:]
    if not targets:
        targets = [os.path.join(PROJECT, "scenes", n) for n in
                   ("single_arm_box.xml", "single_arm_box_photo.xml")]
    for t in targets:
        apply(t)
    return 0


if __name__ == "__main__":
    sys.exit(main())
