"""标定 MuJoCo 桌面的 UV 映射，并用它把真机照片反投影成桌面纹理。

原理
----
1. 用一张 "R=u, G=v" 的编码贴图做桌面材质，emission=1 关掉光照影响；
2. 渲染一帧，对桌面上每个像素：相机射线与 z=0.38 求交得到世界 (x,y)，
   读出该像素的 (R,G) 就是贴图坐标 (u,v)；
3. 最小二乘拟合 [u,v] = A·[x,y] + b，得到 MuJoCo 真实使用的 UV 映射；
4. 反过来：对纹理每个 texel (u,v) 求 (x,y)，再投到真机照片上采样。

用法: python scripts/calib_table_uv.py /tmp/posecheck/clean.png
"""
import os
import sys

import cv2
import numpy as np
import mujoco

os.environ.setdefault("MUJOCO_GL", "egl")
P = os.path.expanduser("~/rjx/piper_x/mujoco")
TABLE_Z = 0.380
TX0, TX1, TY0, TY1 = 0.0, 1.30, -0.88, 0.43
N = 1024


def cam_model(m, d):
    d.qpos[:] = 0
    mujoco.mj_forward(m, d)
    cid = m.camera("main_cam").id
    pos = d.cam_xpos[cid].copy()
    R = d.cam_xmat[cid].reshape(3, 3)
    fovy = np.radians(m.cam_fovy[cid])
    return pos, R, fovy


def main():
    photo_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/posecheck/clean.png"
    photo = cv2.imread(photo_path)
    PH, PW = photo.shape[:2]

    scene = os.path.join(P, "scenes", "table_grasp.xml")
    tree = __import__("xml.etree.ElementTree", fromlist=["ET"])
    root = tree.parse(scene).getroot()
    asset = root.find("asset")
    # 编码贴图
    uu, vv = np.meshgrid(np.linspace(0, 1, N), np.linspace(0, 1, N))
    enc = np.zeros((N, N, 3), np.uint8)
    enc[..., 2] = (uu * 255).astype(np.uint8)      # B = u
    enc[..., 1] = (vv * 255).astype(np.uint8)      # G = v
    cv2.imwrite(os.path.join(P, "assets", "tex", "uv_cal.png"), enc)
    for e in asset.findall("texture[@name='tex_uvcal']"):
        asset.remove(e)
    __import__("xml.etree.ElementTree", fromlist=["ET"]).SubElement(
        asset, "texture", {"name": "tex_uvcal", "type": "2d", "file": "uv_cal.png"})
    for e in asset.findall("material[@name='mat_uvcal']"):
        asset.remove(e)
    __import__("xml.etree.ElementTree", fromlist=["ET"]).SubElement(
        asset, "material", {"name": "mat_uvcal", "texture": "tex_uvcal",
                            "emission": "1", "specular": "0", "shininess": "0"})
    # 桌面 geom 临时换成标定材质
    ptree = tree.parse(os.path.join(P, "parts", "table.xml"))
    proot = ptree.getroot()
    for g in proot.iter("geom"):
        if g.get("name") == "table_top":
            g.set("material", "mat_uvcal")
    ptree.write(os.path.join(P, "parts", "table.xml"), encoding="utf-8", xml_declaration=True)
    tree.ElementTree(root).write(scene, encoding="utf-8", xml_declaration=True)

    m = mujoco.MjModel.from_xml_path(scene)
    d = mujoco.MjData(m)
    pos, R, fovy = cam_model(m, d)
    H, W = 480, 640
    f = (H / 2) / np.tan(fovy / 2)
    ren = mujoco.Renderer(m, H, W)
    ren.update_scene(d, camera=m.camera("main_cam").id)
    img = ren.render().copy()
    cv2.imwrite("/tmp/uv_cal_render.png", img)
    ren.close()

    # 反投影采样，拟合 UV
    uv_px, vs_px = np.meshgrid(np.arange(W), np.arange(H))
    dx = (uv_px - W / 2) / f
    dy = -(vs_px - H / 2) / f
    dirs = np.stack([dx, dy, -np.ones_like(dx)], -1) @ R.T
    t = (TABLE_Z - pos[2]) / dirs[..., 2]
    ok = t > 0
    X = pos[0] + t * dirs[..., 0]
    Y = pos[1] + t * dirs[..., 1]
    on_table = ok & (X >= TX0) & (X <= TX1) & (Y >= TY0) & (Y <= TY1)

    u_obs = img[..., 2].astype(float) / 255.0     # B 通道 = u
    v_obs = img[..., 1].astype(float) / 255.0     # G 通道 = v
    # 只取"贴在桌面上、且颜色不像背景"的像素（编码贴图 B/G 有值，R 恒为 0）
    sel = on_table & (img[..., 0] < 30) & (u_obs + v_obs > 0.02)
    print(f"有效样本 {sel.sum()}")

    A = np.stack([X[sel], Y[sel], np.ones(sel.sum())], 1)
    cu, _, _, _ = np.linalg.lstsq(A, u_obs[sel], rcond=None)
    cv, _, _, _ = np.linalg.lstsq(A, v_obs[sel], rcond=None)
    ru = np.abs(A @ cu - u_obs[sel]).max()
    rv = np.abs(A @ cv - v_obs[sel]).max()
    print(f"u(x,y) = {cu[0]:+.4f}·x {cu[1]:+.4f}·y {cu[2]:+.4f}   残差 {ru*100:.1f}%")
    print(f"v(x,y) = {cv[0]:+.4f}·x {cv[1]:+.4f}·y {cv[2]:+.4f}   残差 {rv*100:.1f}%")

    # 用标定结果生成真机照片纹理
    gu = np.linspace(0, 1, N)
    gv = np.linspace(0, 1, N)
    GU, GV = np.meshgrid(gu, gv)
    M = np.array([[cu[0], cu[1]], [cv[0], cv[1]]])
    Minv = np.linalg.inv(M)
    pts = np.stack([GU.ravel() - cu[2], GV.ravel() - cv[2]], 1) @ Minv.T
    Xs, Ys = pts[:, 0], pts[:, 1]
    # 世界 -> 像素
    Pw = np.stack([Xs, Ys, np.full_like(Xs, TABLE_Z)], 1)
    vcam = (Pw - pos) @ R
    z = -vcam[:, 2]
    u_pix = np.full(len(Pw), np.nan)
    v_pix = np.full(len(Pw), np.nan)
    good = z > 1e-6
    u_pix[good] = PW / 2 + f * vcam[good, 0] / z[good]
    v_pix[good] = PH / 2 - f * vcam[good, 1] / z[good]
    inside = good & (u_pix >= 0) & (u_pix < PW) & (v_pix >= 0) & (v_pix < PH)
    print(f"纹理 texel 可采样比例 {inside.mean()*100:.1f}%")
    mx = np.where(inside, u_pix, -1).astype(np.float32).reshape(N, N)
    my = np.where(inside, v_pix, -1).astype(np.float32).reshape(N, N)
    tex = cv2.remap(photo, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    cv2.imwrite(os.path.join(P, "assets", "tex", "table_top.png"), tex)
    print("已生成 table_top.png（用标定后的 UV）")


if __name__ == "__main__":
    main()
