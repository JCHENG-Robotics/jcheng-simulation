"""用 mesh + 显式平面把照片贴到桌面：UV 由顶点顺序决定，不再依赖 box 的盒面规则。

- 桌面碰撞仍由原来的 box 负责（不可见）
- 上面 0.6 mm 放一块 4 顶点 mesh，材质 = 照片纹理
- 纹理按"平面映射"生成：u=(x-x0)/(x1-x0), v=(y-y0)/(y1-y0)

用法: python scripts/make_table_mesh.py /tmp/posecheck/clean.png [flip_v]
"""
import os
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import mujoco

os.environ.setdefault("MUJOCO_GL", "egl")
P = os.path.expanduser("~/rjx/piper_x/mujoco")
TABLE_Z = 0.380
Z_SKIN = 0.3806
X0, X1, Y0, Y1 = 0.0, 1.30, -0.88, 0.43
N = 1024
FLIP_V = len(sys.argv) > 2 and sys.argv[2] == "1"


def main():
    photo = cv2.imread(sys.argv[1] if len(sys.argv) > 1 else "/tmp/posecheck/clean.png")
    PH, PW = photo.shape[:2]

    m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    mujoco.mj_forward(m, d)
    cid = m.camera("main_cam").id
    pos = d.cam_xpos[cid].copy()
    R = d.cam_xmat[cid].reshape(3, 3)
    f = (PH / 2) / np.tan(np.radians(m.cam_fovy[cid]) / 2)

    # ---- 纹理：平面映射 (u,v) -> (x,y) -> 照片像素 ----
    uu = np.linspace(0, 1, N)
    vv = np.linspace(0, 1, N)
    GU, GV = np.meshgrid(uu, vv)
    X = X0 + GU * (X1 - X0)
    V = GV if not FLIP_V else 1.0 - GV
    Y = Y1 - V * (Y1 - Y0)          # v=0 -> y=Y1(远), v=1 -> y=Y0(近)

    Pw = np.stack([X.ravel(), Y.ravel(), np.full(X.size, TABLE_Z)], 1)
    vcam = (Pw - pos) @ R
    z = -vcam[:, 2]
    u_pix = PW / 2 + f * vcam[:, 0] / z
    v_pix = PH / 2 - f * vcam[:, 1] / z
    inside = (z > 1e-6) & (u_pix >= 0) & (u_pix < PW) & (v_pix >= 0) & (v_pix < PH)
    print(f"texel 可采样比例 {inside.mean()*100:.1f}%")
    mx = np.where(inside, u_pix, -1).astype(np.float32).reshape(N, N)
    my = np.where(inside, v_pix, -1).astype(np.float32).reshape(N, N)
    tex = cv2.remap(photo, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    cv2.imwrite(os.path.join(P, "assets", "tex", "table_planar.png"), tex)
    print("纹理 -> assets/tex/table_planar.png")

    # ---- 场景：加 mesh + 顶层 geom，box 变不可见 ----
    scene = os.path.join(P, "scenes", "table_grasp.xml")
    tree = ET.parse(scene)
    root = tree.getroot()
    asset = root.find("asset")
    for nm in ("tabletop_skin",):
        for e in asset.findall(f"mesh[@name='{nm}']"):
            asset.remove(e)
    verts = f"{X0} {Y0} {Z_SKIN}  {X1} {Y0} {Z_SKIN}  {X1} {Y1} {Z_SKIN}  {X0} {Y1} {Z_SKIN}"
    ET.SubElement(asset, "mesh", {"name": "tabletop_skin", "vertex": verts,
                                  "face": "0 1 2  0 2 3", "inertia": "shell"})
    for nm in ("tex_planar",):
        for e in asset.findall(f"texture[@name='{nm}']"):
            asset.remove(e)
    ET.SubElement(asset, "texture", {"name": "tex_planar", "type": "2d",
                                     "file": "table_planar.png"})
    for nm in ("mat_planar",):
        for e in asset.findall(f"material[@name='{nm}']"):
            asset.remove(e)
    ET.SubElement(asset, "material", {"name": "mat_planar", "texture": "tex_planar",
                                      "texrepeat": "1 1", "texuniform": "false",
                                      "specular": "0.05", "shininess": "0.1"})

    wb = root.find("worldbody")
    for e in wb.findall("body[@name='table_skin']"):
        wb.remove(e)
    link = ET.Element("body", {"name": "table_skin", "pos": "0 0 0"})
    ET.SubElement(link, "geom", {"name": "table_skin_geom", "type": "mesh",
                                 "mesh": "tabletop_skin", "material": "mat_planar",
                                 "contype": "0", "conaffinity": "0", "group": "1"})
    wb.append(link)
    ET.indent(tree, space="  ")
    tree.write(scene, encoding="utf-8", xml_declaration=True)

    # box 桌面改成不可见（保留碰撞）
    ptab = os.path.join(P, "parts", "table.xml")
    t2 = ET.parse(ptab)
    r2 = t2.getroot()
    for g in r2.iter("geom"):
        if g.get("name") == "table_top":
            g.set("material", "table_mat")
            g.set("rgba", "0.62 0.62 0.64 0")
            g.set("group", "3")
    t2.write(ptab, encoding="utf-8", xml_declaration=True)
    print("场景已更新（mesh 贴图 + box 透明碰撞）")

    m = mujoco.MjModel.from_xml_path(scene)
    print("模型加载 OK, nmesh=", m.nmesh)


if __name__ == "__main__":
    main()
