"""给照片版场景补：四面墙（贴真机背景）+ 物块贴图。

用法: python scripts/make_photo_scene2.py /tmp/posecheck/clean.png
产物: scenes/table_grasp_photo.xml（原地更新）、assets/tex/wall.png、object.png
"""
import os
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np

P = os.path.expanduser("~/wyt/piper_kit/mujoco")
PHOTO = sys.argv[1] if len(sys.argv) > 1 else "/tmp/posecheck/clean.png"


def main():
    img = cv2.imread(PHOTO)
    H, W = img.shape[:2]
    tex_dir = os.path.join(P, "assets", "tex")

    # ---- 墙面纹理：取照片里"桌面以外"的区域（地面/墙/杂物），拼成 2x2 ----
    top = img[0:180, 0:W]
    wall = cv2.resize(top, (1280, 360))
    wall = np.vstack([wall, wall[:240]])
    cv2.imwrite(os.path.join(tex_dir, "wall.png"), wall)
    print("wall.png", wall.shape)

    # ---- 物块纹理：照片里目标物的裁剪 ----
    obj = img[238:292, 400:490]
    obj = cv2.resize(obj, (256, 160), interpolation=cv2.INTER_CUBIC)
    cv2.imwrite(os.path.join(tex_dir, "object.png"), obj)
    print("object.png", obj.shape)

    # ---- 更新场景 ----
    sc = os.path.join(P, "scenes", "table_grasp_photo.xml")
    tree = ET.parse(sc)
    root = tree.getroot()
    asset = root.find("asset")
    for nm in ("tex_wall", "tex_obj"):
        for e in asset.findall(f"texture[@name='{nm}']"):
            asset.remove(e)
    ET.SubElement(asset, "texture", {"name": "tex_wall", "type": "2d", "file": "wall.png"})
    ET.SubElement(asset, "texture", {"name": "tex_obj", "type": "2d", "file": "object.png"})
    for nm in ("mat_wall", "mat_obj_photo"):
        for e in asset.findall(f"material[@name='{nm}']"):
            asset.remove(e)
    ET.SubElement(asset, "material", {"name": "mat_wall", "texture": "tex_wall",
                                      "texrepeat": "2 2", "texuniform": "false",
                                      "specular": "0", "shininess": "0"})
    ET.SubElement(asset, "material", {"name": "mat_obj_photo", "texture": "tex_obj",
                                      "texrepeat": "1 1", "texuniform": "false",
                                      "specular": "0.1", "shininess": "0.2"})

    wb = root.find("worldbody")
    for nm in ("wall_back", "wall_left", "wall_right", "wall_front"):
        for b in wb.findall(f"body[@name='{nm}']"):
            wb.remove(b)
    walls = {
        "wall_back":  ("0.65 2.10 1.0", "1.8 0.02 1.0"),
        "wall_front": ("0.65 -1.60 1.0", "1.8 0.02 1.0"),
        "wall_left":  ("-0.95 0.25 1.0", "0.02 1.9 1.0"),
        "wall_right": ("2.25 0.25 1.0", "0.02 1.9 1.0"),
    }
    for name, (pos, size) in walls.items():
        b = ET.SubElement(wb, "body", {"name": name, "pos": pos})
        ET.SubElement(b, "geom", {"name": name + "_geom", "type": "box", "size": size,
                                  "material": "mat_wall", "contype": "0",
                                  "conaffinity": "0", "group": "1"})

    # 物块换材质
    for b in wb.iter("body"):
        if b.get("name") == "target":
            for g in b.iter("geom"):
                g.set("material", "mat_obj_photo")
    ET.indent(tree, space="  ")
    tree.write(sc, encoding="utf-8", xml_declaration=True)
    print("场景已更新")

    import mujoco
    os.environ.setdefault("MUJOCO_GL", "egl")
    m = mujoco.MjModel.from_xml_path(sc)
    print("加载 OK ngeom=", m.ngeom)


if __name__ == "__main__":
    main()
