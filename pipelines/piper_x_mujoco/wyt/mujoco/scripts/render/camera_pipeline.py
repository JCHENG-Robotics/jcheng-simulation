import os as _os, sys as _sys  # _ADDED_SCRIPTS_PATH
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""相机渲染管线: 输出 RGB + 深度 + 内参/外参元数据。

用法:
    python scripts/camera_pipeline.py                 # 所有相机
    python scripts/camera_pipeline.py --cam main_cam  # 指定相机
    python scripts/camera_pipeline.py --out renders/cam --depth   # 需要深度时才加 --depth

输出 (每个相机):
    <out>/<cam>.png           RGB
    <out>/<cam>_meta.json     内参 + 外参 + 分辨率
    (加 --depth 时额外输出 <cam>_depth.npy / _depth.png)
"""
import argparse
import json
import os
import struct
import sys
import zlib

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = HERE
while not os.path.isdir(os.path.join(PROJECT, 'scenes')):
    PROJECT = os.path.dirname(PROJECT)
sys.path.insert(0, os.path.join(PROJECT, "config"))
import sim_config as sc  # noqa


def write_png(path, img):
    """img: (h,w,3) uint8 或 (h,w) uint8"""
    if img.ndim == 2:
        img = np.stack([img] * 3, axis=-1)
    h, w, _ = img.shape
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(h))

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)

    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n"
                + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def cam_spec(cam_name):
    """从配置里取分辨率: 主相机用 main_cam, 否则用 camera 段的公共值"""
    c = sc.SIM["camera"]
    m = sc.SIM.get("main_cam", {})
    if cam_name.startswith(m.get("name", "main_cam")):
        return int(m["width"]), int(m["height"])
    return int(c["width"]), int(c["height"])


def render_one(m, d, cam_name, out_dir, depth_max, want_depth=False):
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
    if cid < 0:
        print(f"  [跳过] 找不到相机 {cam_name}")
        return False
    w, h = cam_spec(cam_name)
    r = mujoco.Renderer(m, h, w)

    depth = None
    if want_depth:
        r.enable_depth_rendering()
        r.update_scene(d, camera=cid)
        depth = r.render().astype(np.float32)
        r.disable_depth_rendering()

    r.update_scene(d, camera=cid)
    rgb = r.render()
    r.close()

    write_png(os.path.join(out_dir, cam_name + ".png"), rgb)

    if want_depth:
        np.save(os.path.join(out_dir, cam_name + "_depth.npy"), depth)
        vis = np.clip(depth / depth_max, 0.0, 1.0)
        vis = (255 * (1.0 - vis)).astype(np.uint8)      # 近处亮、远处暗
        write_png(os.path.join(out_dir, cam_name + "_depth.png"), vis)

    fovy = float(m.cam_fovy[cid])
    fy = h / (2.0 * np.tan(np.radians(fovy) / 2.0))
    fx = fy                                        # 方形像素
    meta = {
        "camera": cam_name,
        "width": w, "height": h,
        "fovy_deg": fovy,
        "fx": fx, "fy": fy,
        "cx": w / 2.0, "cy": h / 2.0,
        "distortion": "none (MuJoCo 无畸变)",
        "pos_world": [float(v) for v in d.cam_xpos[cid]],
        "mat_world": [float(v) for v in d.cam_xmat[cid]],
    }
    if depth is not None:
        meta["depth_unit"] = "meter"
        meta["depth_max_clip"] = depth_max
        meta["depth_stats"] = {
            "min": float(depth.min()), "max": float(depth.max()),
            "mean": float(depth.mean()),
        }
    with open(os.path.join(out_dir, cam_name + "_meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)

    extra = (f"  深度 {depth.min():.3f}~{depth.max():.3f} m" if depth is not None else "")
    print(f"  {cam_name:<12} {w}x{h}  fovy={fovy:.1f}°  fx={fx:.1f}{extra}")
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cam", default=None, help="只渲染指定相机")
    ap.add_argument("--out", default=os.path.join(PROJECT, "renders", "cam"))
    ap.add_argument("--depth", action="store_true", help="同时输出深度图(默认关闭)")
    ap.add_argument("--depth-max", type=float, default=2.0, help="深度可视化上限(米)")
    args = ap.parse_args()

    xml = os.path.join(PROJECT, "scenes", sc.SIM["scene"]["name"] + ".xml")
    m = mujoco.MjModel.from_xml_path(xml)
    d = mujoco.MjData(m)
    sys.path.insert(0, HERE)
    from common import set_pose
    set_pose(m, d, sc.SIM["pose"]["arm"], sc.SIM["pose"]["gripper_mm"] / 1000.0)
    mujoco.mj_forward(m, d)

    os.makedirs(args.out, exist_ok=True)
    cams = ([args.cam] if args.cam else
            [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_CAMERA, i) for i in range(m.ncam)])
    print(f"渲染 {len(cams)} 个相机 -> {args.out}")
    ok = 0
    for c in cams:
        if render_one(m, d, c, args.out, args.depth_max, args.depth):
            ok += 1
    print(f"完成: {ok}/{len(cams)}")


if __name__ == "__main__":
    main()
