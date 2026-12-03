# -*- coding: utf-8 -*-
"""渲染三个颜色候选 (内存中改材质, 不改文件), 拼成一张对比图。"""
import os
import struct
import sys
import zlib

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
import mujoco  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "config"))
import rl_config as C  # noqa

CANDS = [
    ("A 照片原色 (232,168,186)", (0.91, 0.66, 0.73, 1.0)),
    ("B 折中 (235,158,180)", (0.92, 0.62, 0.71, 1.0)),
    ("C 当前 (230,140,166)", (0.90, 0.55, 0.65, 1.0)),
]


def write_png(path, img):
    h, w, _ = img.shape
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(h))

    def ch(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)

    open(path, "wb").write(b"\x89PNG\r\n\x1a\n"
                           + ch(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                           + ch(b"IDAT", zlib.compress(raw, 6)) + ch(b"IEND", b""))


W, H = 560, 380
tiles = []
for name, rgba in CANDS:
    spec = mujoco.MjSpec.from_file(C.SCENE)
    for mat in spec.materials:
        if mat.name == "target_obj":
            mat.rgba = np.array(rgba)
    m = spec.compile()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.65, 0.0, 0.43]
    cam.distance = 0.75
    cam.azimuth = 150.0
    cam.elevation = -28.0
    r = mujoco.Renderer(m, H, W)
    r.update_scene(d, cam)
    tiles.append(r.render().copy())
    r.close()
    print(f"  {name}: rgba={rgba}")

pad = np.full_like(tiles[0], 255)
top = np.hstack([tiles[0], tiles[1]])
bot = np.hstack([tiles[2], pad])
write_png("/tmp/color_grid.png", np.vstack([top, bot]))
print("\n上排: 左A 右B    下排: 左C (右下空白)")
