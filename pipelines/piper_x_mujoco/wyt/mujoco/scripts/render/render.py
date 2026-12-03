import os as _os, sys as _sys  # _ADDED_SCRIPTS_PATH
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离屏渲染, 输出 PNG (不依赖 PIL, 自带极简 PNG 编码)。"""
import argparse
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

import sim_config  # noqa: E402
from common import arm_suffixes, set_pose  # noqa: E402

POSE_ARM = list(sim_config.SIM["pose"]["arm"])
OUT_DIR = os.path.join(PROJECT, "renders")


def write_png(path, rgb):
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        return (struct.pack(">I", len(data)) + tag + data
                + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF))

    png = (b"\x89PNG\r\n\x1a\n"
           + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
           + chunk(b"IDAT", zlib.compress(raw, 9))
           + chunk(b"IEND", b""))
    with open(path, "wb") as f:
        f.write(png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gripper", action="store_true")
    ap.add_argument("--open", type=float, default=30.0, help="夹爪开口 mm")
    ap.add_argument("--scene", action="store_true", help="渲染桌子场景")
    ap.add_argument("--cam", nargs="?", const="auto", default=None,
                    help="从相机出图, 可指定名字, 如 --cam gz_cam_left")
    args = ap.parse_args()

    if args.scene or args.cam:
        name = sim_config.SIM["scene"]["name"]
        m = mujoco.MjModel.from_xml_path(os.path.join(PROJECT, "scenes", name + ".xml"))
    else:
        name = "piper_x_gripper" if args.gripper else "piper_x"
        m = mujoco.MjModel.from_xml_path(os.path.join(PROJECT, "models", name + ".xml"))
    d = mujoco.MjData(m)
    set_pose(m, d, POSE_ARM, args.open / 1000.0)
    mujoco.mj_forward(m, d)

    if args.cam:
        c = sim_config.SIM["camera"]
        cname = c["name"] + arm_suffixes(m)[0] if args.cam == "auto" else args.cam
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, cname)
        r = mujoco.Renderer(m, height=c["height"], width=c["width"])
        r.update_scene(d, camera=cid)
        os.makedirs(OUT_DIR, exist_ok=True)
        out = os.path.join(OUT_DIR, f"{cname}.png")
        write_png(out, r.render())
        r.close()
        import math
        hfov = 2 * math.degrees(math.atan(math.tan(math.radians(m.cam_fovy[cid]) / 2) * c["width"] / c["height"]))
        print("wrote", out, f"({c['width']}x{c['height']}, fovy={m.cam_fovy[cid]:.1f}°, hfov≈{hfov:.1f}°)")
        return
    mujoco.mj_forward(m, d)

    if args.scene:
        c = sim_config.SIM["scene"]["camera"]
        views = {"scene": (c["azimuth"], c["elevation"], c["distance"])}
        lookat = c["lookat"]
    else:
        views = {"iso": (130, -12, 1.05), "front": (90, -6, 1.0), "side": (180, -4, 1.0)}
        lookat = [0.16, 0.0, 0.28]
    r = mujoco.Renderer(m, height=800, width=1000)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = lookat
    for vname, (az, el, dist) in views.items():
        cam.azimuth, cam.elevation, cam.distance = az, el, dist
        r.update_scene(d, cam)
        img = r.render()
        os.makedirs(OUT_DIR, exist_ok=True)
        out = os.path.join(OUT_DIR, f"{name}_{vname}.png")
        write_png(out, img)
        print("wrote", out)
    r.close()


if __name__ == "__main__":
    main()
