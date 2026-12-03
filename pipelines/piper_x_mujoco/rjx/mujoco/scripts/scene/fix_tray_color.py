#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""修正: 把篮子(basket)恢复原色, 把新加的托盘(kongban_plate)改成黑色。

  mat_basket      -> 恢复浅黄 0.930 0.895 0.620 / spec 0.08 / shin 0.15
  mat_mount_plate -> 黑 0.06 0.06 0.07 / spec 0.25 / shin 0.35
同时把 scripts/scene/add_mount_plate.py 里的默认色改成黑, 保证重跑生成器也是黑的。

用法: python fix_tray_color.py <mujoco_dir>
"""
import os
import sys

import mujoco
import xml.etree.ElementTree as ET

MUJOCO = sys.argv[1]

WANT = {
    "mat_basket":      dict(rgba="0.930 0.895 0.620 1", specular="0.08", shininess="0.15"),
    "mat_mount_plate": dict(rgba="0.06 0.06 0.07 1",   specular="0.25", shininess="0.35"),
}

SCENES = ("table_grasp_photo.xml", "single_arm_box_photo.xml",
          "single_arm_box.xml", "table_grasp.xml")

for name in SCENES:
    path = os.path.join(MUJOCO, "scenes", name)
    if not os.path.isfile(path):
        continue
    tree = ET.parse(path)
    root = tree.getroot()
    asset = root.find("asset")
    changed = []
    for m in asset.findall("material"):
        want = WANT.get(m.get("name"))
        if not want:
            continue
        for k, v in want.items():
            if m.get(k) != v:
                m.set(k, v)
                changed.append(m.get("name"))
    if changed:
        ET.indent(tree, space="  ")
        tree.write(path, encoding="utf-8", xml_declaration=True)
    # 读回验证
    m = mujoco.MjModel.from_xml_path(path)
    parts = []
    for mat in ("mat_basket", "mat_mount_plate"):
        mid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_MATERIAL, mat)
        if mid >= 0:
            parts.append("%s=%s" % (mat, [round(float(v), 3) for v in m.mat_rgba[mid]]))
    print("  %-26s %-22s %s" % (name, "patched" if changed else "no change", "  ".join(parts)))

# 生成脚本里的默认材质色
gen = os.path.join(MUJOCO, "scripts", "scene", "add_mount_plate.py")
txt = open(gen, encoding="utf-8").read()
if 'MATERIAL_RGBA = "0.72 0.73 0.75 1"' in txt:
    txt = txt.replace('MATERIAL_RGBA = "0.72 0.73 0.75 1"',
                      'MATERIAL_RGBA = "0.06 0.06 0.07 1"   # 托盘改黑色')
    open(gen, "w", encoding="utf-8").write(txt)
    print("  add_mount_plate.py: 默认色 -> 黑")
else:
    print("  add_mount_plate.py: 无需修改")
