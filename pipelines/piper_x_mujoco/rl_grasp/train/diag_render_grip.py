# -*- coding: utf-8 -*-
"""渲染夹爪特写: 张开 90mm 和闭合, 从两个角度看。"""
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


def write_png(path, img):
    h, w, _ = img.shape
    raw = b"".join(b"\x00" + img[y].tobytes() for y in range(h))

    def ch(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)

    open(path, "wb").write(b"\x89PNG\r\n\x1a\n"
                           + ch(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                           + ch(b"IDAT", zlib.compress(raw, 6)) + ch(b"IEND", b""))


m = mujoco.MjModel.from_xml_path(C.SCENE)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)

gj = m.jnt_qposadr[m.joint("gripper").id]
gact = m.actuator("act_gripper").id
f1 = m.body("gripper_link1").id

# 抓手附近
gpos = d.xpos[f1].copy()

W, H = 480, 360
r = mujoco.Renderer(m, H, W)
tiles = []
for gap in (0.09, 0.0):
    d.qpos[gj] = gap
    d.ctrl[gact] = gap
    for _ in range(500):
        mujoco.mj_step(m, d)
    for view in ("side", "front"):
        cam = mujoco.MjvCamera()
        cam.lookat[:] = d.xpos[f1]
        cam.distance = 0.22
        if view == "side":
            cam.azimuth, cam.elevation = 0.0, -10.0
        else:
            cam.azimuth, cam.elevation = 90.0, -10.0
        r.update_scene(d, cam)
        tiles.append(r.render().copy())
r.close()

grid = np.vstack([np.hstack([tiles[0], tiles[1]]),
                  np.hstack([tiles[2], tiles[3]])])
write_png("/tmp/grip_views.png", grid)
print("上排: 张开90mm(左=侧视 右=前视)   下排: 闭合(左=侧视 右=前视)")
print(f"手指位置: link1 {np.round(d.xpos[f1],4)}")
