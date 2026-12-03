"""B 档：搭一个"实验室房间"，让三个相机都能看到同一套 3D 环境。

- 地面：从实验室照片裁一块大理石纹理，铺在 ground 上
- 墙/天花板：白墙
- 三个大件：黄椅子、白色圆柱、红色消防柜、木色工作台（都是简单几何）
- 全部 contype=0（纯视觉）

用法: python scripts/build_lab_env.py /tmp/lab_pano.jpg
"""
import os
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np

P = os.path.expanduser("~/rjx/piper_x/mujoco")
SCENE = os.path.join(P, "scenes", "table_grasp_photo.xml")


def med(img, y0, y1, x0, x1):
    patch = img[y0:y1, x0:x1].reshape(-1, 3)
    m = np.median(patch, 0)          # BGR
    return (m[2] / 255, m[1] / 255, m[0] / 255)


def main():
    pano = cv2.imread(sys.argv[1] if len(sys.argv) > 1 else "/tmp/lab_pano.jpg")
    H, W = pano.shape[:2]
    print("lab_pano", W, H)

    # 地面纹理：照片下方的大理石区域，裁一块 512x512
    y0, y1 = int(H * 0.62), int(H * 0.95)
    x0, x1 = int(W * 0.05), int(W * 0.55)
    floor = pano[y0:y1, x0:x1]
    floor = cv2.resize(floor, (512, 512))
    cv2.imwrite(os.path.join(P, "assets", "tex", "floor.png"), floor)
    print(f"floor.png 取自 ({x0},{y0})-({x1},{y1})")

    wall_c = med(pano, int(H * 0.05), int(H * 0.15), int(W * 0.45), int(W * 0.60))
    print("墙色", np.round(wall_c, 3))

    # 场景
    tree = ET.parse(SCENE)
    root = tree.getroot()
    asset = root.find("asset")
    for nm in ("tex_floor",):
        for e in asset.findall(f"texture[@name='{nm}']"):
            asset.remove(e)
    ET.SubElement(asset, "texture", {"name": "tex_floor", "type": "2d", "file": "floor.png"})
    for nm in ("mat_floor", "mat_wall", "mat_ceil", "mat_chair", "mat_red", "mat_wood"):
        for e in asset.findall(f"material[@name='{nm}']"):
            asset.remove(e)

    def mat(name, rgba, tex=None):
        d = {"name": name, "rgba": "%.3f %.3f %.3f 1" % rgba,
             "specular": "0.05", "shininess": "0.1"}
        if tex:
            d["texture"] = tex
            d["texrepeat"] = "6 6"
            d["texuniform"] = "true"
        ET.SubElement(asset, "material", d)

    mat("mat_floor", (0.30, 0.30, 0.32), tex="tex_floor")
    mat("mat_wall", wall_c)
    mat("mat_ceil", (0.95, 0.95, 0.93))
    mat("mat_chair", (0.82, 0.82, 0.08))
    mat("mat_red", (0.72, 0.08, 0.08))
    mat("mat_wood", (0.60, 0.45, 0.30))

    wb = root.find("worldbody")
    # 地面换材质
    for g in wb.iter("geom"):
        if g.get("name") == "floor":
            g.set("material", "mat_floor")
    # 清掉旧的墙/天花板/家具
    for nm in ("wall_back", "wall_front", "wall_left", "wall_right",
               "ceiling", "prop_chair_seat", "prop_chair_back", "prop_pillar",
               "prop_cabinet", "prop_bench"):
        for b in wb.findall(f"body[@name='{nm}']"):
            wb.remove(b)

    def box(name, pos, size, material):
        b = ET.SubElement(wb, "body", {"name": name, "pos": pos})
        ET.SubElement(b, "geom", {"name": name + "_geom", "type": "box", "size": size,
                                  "material": material, "contype": "0",
                                  "conaffinity": "0", "group": "1", "mass": "0"})

    # 房间
    box("wall_back", "0.70 2.20 1.10", "2.0 0.02 1.10", "mat_wall")
    box("wall_left", "-1.40 0.30 1.10", "0.02 2.0 1.10", "mat_wall")
    box("wall_right", "2.80 0.30 1.10", "0.02 2.0 1.10", "mat_wall")
    box("ceiling", "0.70 0.30 2.21", "2.1 2.1 0.01", "mat_ceil")
    # 家具
    box("prop_chair_seat", "1.30 1.05 0.45", "0.24 0.24 0.03", "mat_chair")
    box("prop_chair_back", "1.30 1.26 0.72", "0.22 0.03 0.25", "mat_chair")
    box("prop_cabinet", "2.10 2.16 1.15", "0.18 0.03 0.28", "mat_red")
    box("prop_bench", "0.05 1.95 0.75", "0.60 0.30 0.02", "mat_wood")
    b = ET.SubElement(wb, "body", {"name": "prop_pillar", "pos": "1.95 1.55 1.10"})
    ET.SubElement(b, "geom", {"name": "prop_pillar_geom", "type": "cylinder",
                              "size": "0.28 1.10", "material": "mat_wall",
                              "contype": "0", "conaffinity": "0", "group": "1", "mass": "0"})
    ET.indent(tree, space="  ")
    tree.write(SCENE, encoding="utf-8", xml_declaration=True)
    print("场景已更新")

    import mujoco
    os.environ.setdefault("MUJOCO_GL", "egl")
    m = mujoco.MjModel.from_xml_path(SCENE)
    print("加载 OK ngeom=", m.ngeom, "mass", round(m.body_subtreemass[0], 1))


if __name__ == "__main__":
    main()
