"""生成"照片贴图版"场景（与基线 table_grasp.xml 并存）。

与基线的区别：
  * 桌面上加一块 4 顶点 mesh（比 box 高 0.6 mm），带**显式 texcoord**，
    纹理是从真机照片反投影出来的俯视图 —— 不依赖 MuJoCo 的默认 UV 规则
  * 桌子后方加一块背景板，贴照片上半部分（地面/墙/杂物）
  * 其余（机械臂、物块、物理）与基线完全一致

输出：scenes/table_grasp_photo.xml

用法: python scripts/make_photo_scene.py /tmp/posecheck/clean.png
"""
import os
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import mujoco

os.environ.setdefault("MUJOCO_GL", "egl")
P = os.path.expanduser("~/rjx/piper_x/mujoco")
TABLE_Z, Z_SKIN = 0.380, 0.3806
X0, X1, Y0, Y1 = 0.0, 1.30, -0.88, 0.43
N = 1024


def main():
    photo_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/posecheck/clean.png"
    photo = cv2.imread(photo_path)
    PH, PW = photo.shape[:2]

    m0 = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d0 = mujoco.MjData(m0)
    d0.qpos[:] = 0
    mujoco.mj_forward(m0, d0)
    cid = m0.camera("main_cam").id
    pos = d0.cam_xpos[cid].copy()
    R = d0.cam_xmat[cid].reshape(3, 3)
    f = (PH / 2) / np.tan(np.radians(m0.cam_fovy[cid]) / 2)

    # ---- 桌面俯视纹理：u 沿 +x, v 沿 +y（v=0 -> 近边 y=Y0）----
    uu = np.linspace(0, 1, N)
    vv = np.linspace(0, 1, N)
    GU, GV = np.meshgrid(uu, vv)
    X = X0 + GU * (X1 - X0)
    Y = Y0 + GV * (Y1 - Y0)
    Pw = np.stack([X.ravel(), Y.ravel(), np.full(X.size, TABLE_Z)], 1)
    vc = (Pw - pos) @ R
    z = -vc[:, 2]
    up = PW / 2 + f * vc[:, 0] / z
    vp = PH / 2 - f * vc[:, 1] / z
    inside = (z > 1e-6) & (up >= 0) & (up < PW) & (vp >= 0) & (vp < PH)
    print(f"桌面贴图可采样比例 {inside.mean()*100:.1f}%")
    mx = np.where(inside, up, -1).astype(np.float32).reshape(N, N)
    my = np.where(inside, vp, -1).astype(np.float32).reshape(N, N)
    tex = cv2.remap(photo, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    cv2.imwrite(os.path.join(P, "assets", "tex", "table_photo.png"), tex)

    # ---- 背景纹理：照片中桌面远边以上 ----
    far_v = int(np.nanmax([[f * 0 + 0]]))
    far_v = 187
    bg = photo[0:far_v]
    bg = cv2.resize(bg, (1600, int(1600 * far_v / PW)))
    cv2.imwrite(os.path.join(P, "assets", "tex", "bg_photo.png"), bg)
    print("纹理就绪")

    # ---- 组场景 ----
    tree = ET.parse(os.path.join(P, "scenes", "table_grasp.xml"))
    root = tree.getroot()
    root.set("model", "table_grasp_photo")
    comp = root.find("compiler")
    comp.set("texturedir", "../assets/tex")
    asset = root.find("asset")
    # 夹爪(两个爪片)改成哑光白: 它们用 finger_metal, 底座/手臂/垫片不受影响
    for _m in asset.findall("material"):
        if _m.get("name") == "finger_metal":
            _m.set("rgba", "0.93 0.93 0.91 1")
            _m.set("specular", "0.12")
            _m.set("shininess", "0.35")
    ET.SubElement(asset, "texture", {"name": "tex_table_photo", "type": "2d",
                                     "file": "table_photo.png"})
    ET.SubElement(asset, "material", {"name": "mat_table_photo",
                                      "texture": "tex_table_photo",
                                      "texrepeat": "1 1", "texuniform": "false",
                                      "specular": "0.05", "shininess": "0.1"})
    ET.SubElement(asset, "texture", {"name": "tex_bg_photo", "type": "2d",
                                     "file": "bg_photo.png"})
    ET.SubElement(asset, "material", {"name": "mat_bg_photo",
                                      "texture": "tex_bg_photo",
                                      "texrepeat": "1 1", "texuniform": "false",
                                      "specular": "0", "shininess": "0"})
    # 桌面蒙皮：4 顶点 + 显式 texcoord
    verts = (f"{X0} {Y0} {Z_SKIN}  {X1} {Y0} {Z_SKIN}  {X1} {Y1} {Z_SKIN}  {X0} {Y1} {Z_SKIN}")
    texco = "0 0  1 0  1 1  0 1"
    ET.SubElement(asset, "mesh", {"name": "table_skin_mesh", "vertex": verts,
                                  "texcoord": texco, "face": "0 1 2  0 2 3",
                                  "inertia": "shell"})
    wb = root.find("worldbody")
    skin = ET.SubElement(wb, "body", {"name": "table_skin", "pos": "0 0 0"})
    ET.SubElement(skin, "geom", {"name": "table_skin_geom", "type": "mesh",
                                 "mesh": "table_skin_mesh", "material": "mat_table_photo",
                                 "contype": "0", "conaffinity": "0", "group": "1"})
    # 背景板
    bg_body = ET.SubElement(wb, "body", {"name": "bg_board", "pos": "0.65 1.35 0.95",
                                         "quat": "0.707 0.707 0 0"})
    ET.SubElement(bg_body, "geom", {"name": "bg_geom", "type": "plane",
                                    "size": "2.6 1.5 0.05", "material": "mat_bg_photo",
                                    "contype": "0", "conaffinity": "0", "group": "1"})
    # 基线桌面 box 在照片版里隐藏（保留碰撞）
    pt = os.path.join(P, "parts", "table.xml")
    # 不改 parts（两个场景共用），改成在场景里覆盖：给 box 加透明度不行，
    # 这里用把 box 材质设为纯色 + group 隐藏（MuJoCo 按 group 可见性由 viewer 控制，
    # 渲染器默认全画，所以改成把 box 顶面下沉 0.6mm 由蒙皮盖住即可）
    ET.indent(tree, space="  ")
    out = os.path.join(P, "scenes", "table_grasp_photo.xml")
    tree.write(out, encoding="utf-8", xml_declaration=True)
    print(f"已生成 {out}")

    m = mujoco.MjModel.from_xml_path(out)
    print("加载 OK: ngeom=", m.ngeom, "ntex=", m.ntex)

    # 渲染对比
    from PIL import Image
    outs = []
    for name in ("table_grasp", "table_grasp_photo"):
        mm = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", name + ".xml"))
        dd = mujoco.MjData(mm)
        dd.qpos[:] = 0
        mujoco.mj_forward(mm, dd)
        rr = mujoco.Renderer(mm, 480, 640)
        rr.update_scene(dd, camera=mm.camera("main_cam").id)
        outs.append(Image.fromarray(rr.render().copy()))
        rr.close()
    side = Image.new("RGB", (1280, 480))
    side.paste(outs[0], (0, 0))
    side.paste(outs[1], (640, 0))
    side.save("/tmp/scene_compare.png")
    print("对比图 /tmp/scene_compare.png")


if __name__ == "__main__":
    main()
