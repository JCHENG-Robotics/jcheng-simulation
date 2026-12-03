"""生成单臂（右臂）任务场景：米白盒子 + 桌面红框目标区。

基于基线 scenes/table_grasp.xml（无贴图版），只保留 _R 臂。
红框位置假设（改这里即可）：
    距右端 x=1.3 边 25 cm、距远边 y=0.43 边 14.7 cm
"""
import os
import xml.etree.ElementTree as ET

P = os.path.expanduser("~/wyt/piper_kit/mujoco")
SRC = os.path.join(P, "scenes", "table_grasp.xml")
DST = os.path.join(P, "scenes", "single_arm_box.xml")

# ---- 任务参数（改这里） ----
BOX_L, BOX_W, BOX_H = 0.124, 0.082, 0.045      # 长宽高 (m)
BOX_XY = (0.9396409005, -0.1013138282)                          # 盒子初始位置（右臂附近）
BOX_MASS = 0.05

FRAME_L, FRAME_W = 0.155, 0.135                 # 红框外沿 长(y) x 宽(x)
LINE_W = 0.015                                  # 红线宽
D_X = 0.25                                      # 短边(13.5,沿y)距 B 边 x=1.3
D_Y = 0.15                                     # 长边(15.5,沿x)距 C 边 y=0.43
TABLE_Z = 0.380
X_RIGHT, Y_FAR = 1.30, 0.43
LINE_H = 0.0015                                 # 红线厚度


def main():
    tree = ET.parse(SRC)
    root = tree.getroot()
    root.set("model", "single_arm_box")

    # 1) 双臂都保留（任务只用右臂）

    wb = root.find("worldbody")
    # 2) 去掉左臂底座板、旧目标物
    for b in list(wb.findall("body")):
        if b.get("name") in ("target",):
            wb.remove(b)
    # 3) 接触排除改成右臂
    ct = root.find("contact")
    if ct is None:
        ct = ET.SubElement(root, "contact")
    have = {(e.get("body1"), e.get("body2")) for e in ct.findall("exclude")}
    for b1, b2 in (("base_link", "link1"), ("base_link_R", "link1_R")):
        if (b1, b2) not in have:
            ET.SubElement(ct, "exclude", {"body1": b1, "body2": b2})

    # 4) 材质：米白 / 红
    asset = root.find("asset")
    for nm, rgba in (("mat_box", "0.96 0.93 0.62 1"), ("mat_red_line", "0.85 0.12 0.10 1")):
        for e in asset.findall(f"material[@name='{nm}']"):
            asset.remove(e)
        ET.SubElement(asset, "material", {"name": nm, "rgba": rgba,
                                          "specular": "0.05", "shininess": "0.1"})

    # 5) 目标盒子
    b = ET.SubElement(wb, "body", {"name": "target",
                                   "pos": f"{BOX_XY[0]} {BOX_XY[1]} {TABLE_Z + BOX_H/2 + 0.002}"})
    ET.SubElement(b, "freejoint", {"name": "target_free"})
    ET.SubElement(b, "geom", {"name": "target_geom", "type": "box",
                              "size": f"{BOX_L/2:.4f} {BOX_W/2:.4f} {BOX_H/2:.4f}",
                              "mass": str(BOX_MASS), "material": "mat_box",
                              "friction": "1.0 0.02 0.001", "condim": "3"})

    # 6) 红框（四条，视觉体）
    x_near = X_RIGHT - D_X            # 短边(13.5, 平行 y)距 B 25cm -> x
    y_far = Y_FAR - D_Y               # 长边(15.5, 平行 x)距 C 14.7cm -> y
    x0, x1 = x_near - FRAME_L, x_near  # x 范围（向左 15.5 cm）
    y0, y1 = y_far - FRAME_W, y_far    # y 范围（向左 13.5 cm）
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

    ET.indent(tree, space="  ")
    tree.write(DST, encoding="utf-8", xml_declaration=True)

    print(f"盒子: {BOX_L*100:.1f} x {BOX_W*100:.1f} x {BOX_H*100:.1f} cm, 放在 {BOX_XY}")
    print(f"红框外沿: x[{x0:.3f}, {x1:.3f}] y[{y0:.3f}, {y1:.3f}]  "
          f"({FRAME_W*100:.1f} x {FRAME_L*100:.1f} cm), 线宽 {LINE_W*100:.1f} cm")
    print(f"输出: {DST}")

    import mujoco
    m = mujoco.MjModel.from_xml_path(DST)
    print(f"加载 OK: nbody={m.nbody} ngeom={m.ngeom} nu={m.nu}")


if __name__ == "__main__":
    main()
