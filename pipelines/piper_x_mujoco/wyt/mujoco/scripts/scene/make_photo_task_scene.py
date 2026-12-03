"""生成"带贴图版"单臂任务场景：在 table_grasp_photo.xml 基础上
把圆柱物块换成淡黄色盒子，并加上红框。

参数与无贴图版一致：
  盒子 12.4 x 8.2 x 4.5 cm @ (1.00, -0.16)
  红框 15.5(沿x) x 13.5(沿y)，线宽 1.5 cm
       长边距 C 边(y=0.43) 14.7 cm，短边距 B 边(x=1.3) 25 cm
"""
import os
import xml.etree.ElementTree as ET

P = os.path.expanduser("~/wyt/piper_kit/mujoco")
SRC = os.path.join(P, "scenes", "table_grasp_photo.xml")
DST = os.path.join(P, "scenes", "single_arm_box_photo.xml")

BOX_L, BOX_W, BOX_H = 0.124, 0.082, 0.045
BOX_XY = (0.9396409005, -0.1013138282)
BOX_MASS = 0.05
FRAME_L, FRAME_W, LINE_W = 0.155, 0.135, 0.015
D_X, D_Y = 0.25, 0.15
TABLE_Z, X_RIGHT, Y_FAR = 0.380, 1.30, 0.43
LINE_H = 0.0015


def main():
    tree = ET.parse(SRC)
    root = tree.getroot()
    root.set("model", "single_arm_box_photo")

    asset = root.find("asset")
    for nm, rgba in (("mat_box", "1 1 1 1"), ("mat_red_line", "0.85 0.12 0.10 1")):
        for e in asset.findall(f"material[@name='{nm}']"):
            asset.remove(e)
        attributes = {"name": nm, "rgba": rgba, "specular": "0.05", "shininess": "0.1"}
        if nm == "mat_box":
            attributes.update(specular="0.01", shininess="0.05")
            for old_texture in asset.findall("texture[@name='tex_box_visual_05']"):
                asset.remove(old_texture)
            ET.SubElement(asset, "texture", {"name": "tex_box_visual_05", "type": "2d", "file": "box_real_grid.png"})
            attributes.update(texture="tex_box_visual_05", texrepeat="1 1", texuniform="false")
        ET.SubElement(asset, "material", attributes)

    wb = root.find("worldbody")
    for b in list(wb.findall("body")):
        if b.get("name") in ("target", "goal_frame"):
            wb.remove(b)

    b = ET.SubElement(wb, "body", {"name": "target",
                                   "pos": f"{BOX_XY[0]} {BOX_XY[1]} {TABLE_Z + BOX_H/2 + 0.002}"})
    ET.SubElement(b, "freejoint", {"name": "target_free"})
    ET.SubElement(b, "geom", {"name": "target_geom", "type": "box",
                              "size": f"{BOX_L/2:.4f} {BOX_W/2:.4f} {BOX_H/2:.4f}",
                              "mass": str(BOX_MASS), "material": "mat_box",
                              "friction": "1.0 0.02 0.001", "condim": "3"})

    x_near = X_RIGHT - D_X
    y_far = Y_FAR - D_Y
    x0, x1 = x_near - FRAME_L, x_near
    y0, y1 = y_far - FRAME_W, y_far
    frame = ET.SubElement(wb, "body", {"name": "goal_frame", "pos": "0 0 0"})
    z = TABLE_Z + LINE_H / 2 + 0.0005
    hz = LINE_H / 2
    strips = [
        ("line_x0", f"{(x0 + LINE_W/2):.4f} {(y0+y1)/2:.4f} {z:.4f}",
         f"{LINE_W/2:.4f} {(y1-y0)/2:.4f} {hz:.4f}"),
        ("line_x1", f"{(x1 - LINE_W/2):.4f} {(y0+y1)/2:.4f} {z:.4f}",
         f"{LINE_W/2:.4f} {(y1-y0)/2:.4f} {hz:.4f}"),
        ("line_y0", f"{(x0+x1)/2:.4f} {(y0 + LINE_W/2):.4f} {z:.4f}",
         f"{(x1-x0)/2:.4f} {LINE_W/2:.4f} {hz:.4f}"),
        ("line_y1", f"{(x0+x1)/2:.4f} {(y1 - LINE_W/2):.4f} {z:.4f}",
         f"{(x1-x0)/2:.4f} {LINE_W/2:.4f} {hz:.4f}"),
    ]
    for name, pos, size in strips:
        ET.SubElement(frame, "geom", {"name": name, "type": "box", "size": size,
                                      "pos": pos, "material": "mat_red_line",
                                      "contype": "0", "conaffinity": "0",
                                      "group": "1", "mass": "0"})

    # 2026-11-23 (wyt): 右臂 base_link_R/link1_R 的碰撞排除, 缺了 1 号关节会被卡死 (同 make_single_arm_scene)
    ct = root.find("contact")
    if ct is None:
        ct = ET.SubElement(root, "contact")
    have = {(e.get("body1"), e.get("body2")) for e in ct.findall("exclude")}
    for b1, b2 in (("base_link", "link1"), ("base_link_R", "link1_R")):
        if (b1, b2) not in have:
            ET.SubElement(ct, "exclude", {"body1": b1, "body2": b2})

    ET.indent(tree, space="  ")
    tree.write(DST, encoding="utf-8", xml_declaration=True)
    print(f"红框 x[{x0:.3f},{x1:.3f}] y[{y0:.3f},{y1:.3f}]")
    print(f"输出 {DST}")

    import mujoco
    m = mujoco.MjModel.from_xml_path(DST)
    print(f"加载 OK: nbody={m.nbody} ngeom={m.ngeom} nu={m.nu} ntex={m.ntex}")


if __name__ == "__main__":
    main()
