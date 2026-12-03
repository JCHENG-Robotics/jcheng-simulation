"""把真机照片贴进 MuJoCo：桌面（反投影成俯视纹理）+ 背景板 + 地面。

参数全部来自模型里的 main_cam（已知位姿+内参），所以桌面纹理是"逆透视"采样，
不会出现二次透视；背景板放在桌子后方，做近似背景。

用法:
    python scripts/add_photo_textures.py /tmp/posecheck/new_first.png
"""
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import cv2
import mujoco

P = os.path.expanduser("~/wyt/piper_kit/mujoco")
TABLE_Z = 0.380
TX0, TX1 = 0.0, 1.30          # 桌面 x 范围
TY0, TY1 = -0.88, 0.43        # 桌面 y 范围
TEX_N = 1024


def main():
    src = sys.argv[1] if len(sys.argv) > 1 else "/tmp/posecheck/new_first.png"
    img = cv2.imread(src)
    H, W = img.shape[:2]
    print(f"照片 {src} {W}x{H}")

    # ---- 遮掉：目标物、篮子、左右两只夹爪（它们不属于桌面）----
    RECTS = [
        (188, 108, 300, 202),    # 篮子
        (400, 238, 490, 292),    # 目标物（彩色包装）
        (0,   175, 168, 365),    # 左臂夹爪
        (470, 165, 640, 315),    # 右臂夹爪
    ]
    mask = np.zeros((H, W), np.uint8)
    for x0, y0, x1, y1 in RECTS:
        mask[max(0, y0):min(H, y1), max(0, x0):min(W, x1)] = 255
    cv2.imwrite("/tmp/posecheck/mask.png", mask)
    img = cv2.inpaint(img, mask, 15, cv2.INPAINT_TELEA)
    cv2.imwrite("/tmp/posecheck/clean.png", img)
    print(f"  已遮罩 {len(RECTS)} 个区域（篮子/目标物/左右夹爪）")

    m = mujoco.MjModel.from_xml_path(os.path.join(P, "scenes", "table_grasp.xml"))
    d = mujoco.MjData(m)
    d.qpos[:] = 0
    mujoco.mj_forward(m, d)
    cid = m.camera("main_cam").id
    pos = d.cam_xpos[cid].copy()
    R = d.cam_xmat[cid].reshape(3, 3)
    fovy = np.radians(m.cam_fovy[cid])
    f = (H / 2) / np.tan(fovy / 2)

    def proj(pts):
        """世界点 (N,3) -> 像素 (N,2)，点在相机后方返回 nan。"""
        v = (pts - pos) @ R            # 相机系
        z = -v[:, 2]
        ok = z > 1e-6
        u = np.full(len(pts), np.nan)
        vv = np.full(len(pts), np.nan)
        u[ok] = W / 2 + f * v[ok, 0] / z[ok]
        vv[ok] = H / 2 - f * v[ok, 1] / z[ok]
        return np.stack([u, vv], 1)

    # ---------- 桌面纹理：逐 texel 反投影采样 ----------
    gx = np.linspace(TX0, TX1, TEX_N)
    gy = np.linspace(TY1, TY0, TEX_N)        # 图像行从上到下 = y 从大到小
    GX, GY = np.meshgrid(gx, gy)
    pts = np.stack([GX.ravel(), GY.ravel(), np.full(GX.size, TABLE_Z)], 1)
    uv = proj(pts).reshape(TEX_N, TEX_N, 2)

    valid = np.isfinite(uv[..., 0])
    print(f"  桌面 texel 落在照片内的比例: {valid.mean()*100:.1f}%")

    mapx = np.where(valid, uv[..., 0], -1).astype(np.float32)
    mapy = np.where(valid, uv[..., 1], -1).astype(np.float32)
    table = cv2.remap(img, mapx, mapy, cv2.INTER_LINEAR,
                      borderMode=cv2.BORDER_REPLICATE)
    # 照片外的区域（靠近相机那半张桌子）用边缘颜色铺
    known = cv2.remap(img, mapx, mapy, cv2.INTER_LINEAR)
    table[~valid] = known[~valid]

    os.makedirs(os.path.join(P, "assets", "tex"), exist_ok=True)
    tp = os.path.join(P, "assets", "tex", "table_top.png")
    cv2.imwrite(tp, table)
    print(f"  桌面纹理 -> {tp}")

    # ---------- 背景：照片桌面远边以上的部分 ----------
    far_v = int(np.nanmax(proj(np.array([[0, TY1, TABLE_Z], [1.3, TY1, TABLE_Z]]))[:, 1]))
    far_v = max(120, min(far_v, H - 10))
    bg = img[0:far_v].copy()
    # 横向扩展到更宽，避免背景板边缘露馅
    bg = cv2.resize(bg, (1600, int(1600 * far_v / W)))
    bp = os.path.join(P, "assets", "tex", "background.png")
    cv2.imwrite(bp, bg)
    print(f"  背景纹理 -> {bp} (取自照片 0..{far_v} 行)")

    # ---------- 改场景 ----------
    scene = os.path.join(P, "scenes", "table_grasp.xml")
    tree = ET.parse(scene)
    root = tree.getroot()
    comp = root.find("compiler")
    comp.set("texturedir", "../assets/tex")
    asset = root.find("asset")
    for name, fname in (("tex_table", "table_top.png"), ("tex_bg", "background.png")):
        for old in asset.findall(f"texture[@name='{name}']"):
            asset.remove(old)
        ET.SubElement(asset, "texture", {"name": name, "type": "2d",
                                         "file": fname})
    for nm in ("mat_table", "mat_bg"):
        for old in asset.findall(f"material[@name='{nm}']"):
            asset.remove(old)
    ET.SubElement(asset, "material", {"name": "mat_table", "texture": "tex_table",
                                      "texrepeat": "1 1", "texuniform": "false",
                                      "specular": "0.05", "shininess": "0.1"})
    ET.SubElement(asset, "material", {"name": "mat_bg", "texture": "tex_bg",
                                      "texrepeat": "1 1", "texuniform": "false",
                                      "specular": "0", "shininess": "0"})

    # 桌面 geom 用新材质
    parts = os.path.join(P, "parts", "table.xml")
    ptree = ET.parse(parts)
    proot = ptree.getroot()
    changed = False
    for g in proot.iter("geom"):
        if g.get("name") == "table_top":
            g.set("material", "mat_table")
            changed = True
    ptree.write(parts, encoding="utf-8", xml_declaration=True)
    print(f"  桌面材质已替换: {changed}")

    # 背景板（放在桌子远边后方，垂直于相机视线附近）
    wb = root.find("worldbody")
    for old in wb.findall("body[@name='bg_board']"):
        wb.remove(old)
    bg_body = ET.SubElement(wb, "body", {"name": "bg_board", "pos": "0.65 1.30 0.95",
                                         "quat": "0.707 0.707 0 0"})
    ET.SubElement(bg_body, "geom", {"name": "bg_geom", "type": "plane",
                                    "size": "2.4 1.4 0.05", "material": "mat_bg",
                                    "contype": "0", "conaffinity": "0",
                                    "group": "1"})
    ET.indent(tree, space="  ")
    tree.write(scene, encoding="utf-8", xml_declaration=True)
    print(f"  场景已更新: {scene}")

    # ---------- 验证：能加载 ----------
    mujoco.MjModel.from_xml_path(scene)
    print("模型加载 OK")


if __name__ == "__main__":
    main()
