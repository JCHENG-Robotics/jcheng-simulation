"""测量两个点之间的距离：窗口里看标记，终端里用命令微调。

用法:
    python scripts/diag/measure_points.py --xml scenes/single_arm_box_photo.xml

窗口里：红球 = P1，蓝球 = P2（也可以双击选中后拖动）。
终端命令（单位 mm）:
    p1 950 -50 420      直接设定 P1
    p2 1050 150 420     直接设定 P2
    m1 10 0 0           把 P1 沿 x 移 +10 mm（m2 同理）
    s                   打印当前结果
    q                   退出

任何改动后都会打印：Δx/Δy/Δz 与直线距离，并写入 /tmp/measure_points.txt
"""
import argparse
import os
import sys
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np

STATE = {"p": [np.array([0.95, -0.05, 0.42]), np.array([1.05, 0.15, 0.42])],
         "quit": False}


def inject(path, out):
    s = open(path, encoding="utf-8").read()
    bodies = ""
    for i, (name, color) in enumerate((("pt1", "0.95 0.20 0.15 1"), ("pt2", "0.15 0.45 0.95 1"))):
        p = STATE["p"][i]
        bodies += (
            f'    <body name="{name}" mocap="true" pos="{p[0]} {p[1]} {p[2]}">\n'
            f'      <geom name="{name}_geom" type="sphere" size="0.006" rgba="{color}"\n'
            f'            contype="0" conaffinity="0" group="1" mass="0" />\n'
            f"    </body>\n")
    s = s.replace("</worldbody>", bodies + "  </worldbody>", 1)
    open(out, "w", encoding="utf-8").write(s)


def report(d):
    p1, p2 = d.mocap_pos[0], d.mocap_pos[1]
    dxyz = (p2 - p1) * 1000
    dist = float(np.linalg.norm(dxyz))
    line = (f"P1({p1[0]*1000:7.1f},{p1[1]*1000:7.1f},{p1[2]*1000:7.1f})  "
            f"P2({p2[0]*1000:7.1f},{p2[1]*1000:7.1f},{p2[2]*1000:7.1f})  "
            f"Δ=({dxyz[0]:7.1f},{dxyz[1]:7.1f},{dxyz[2]:7.1f})  |Δ|={dist:.2f} mm")
    print(line, flush=True)
    with open("/tmp/measure_points.txt", "w", encoding="utf-8") as f:
        f.write(line + "\n")
    return line


def viewer_thread(m, d):
    with mujoco.viewer.launch_passive(m, d) as v:
        while v.is_running() and not STATE["quit"]:
            # 允许鼠标拖动：把用户拖动后的 mocap 位置读回来
            STATE["p"][0] = d.mocap_pos[0].copy()
            STATE["p"][1] = d.mocap_pos[1].copy()
            v.sync()
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xml", default="scenes/single_arm_box_photo.xml")
    args = ap.parse_args()

    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    xml = args.xml if os.path.isabs(args.xml) else os.path.join(root, args.xml)
    tmp = os.path.join(os.path.dirname(xml), "_measure_scene.xml")
    inject(xml, tmp)

    m = mujoco.MjModel.from_xml_path(tmp)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    t = threading.Thread(target=viewer_thread, args=(m, d), daemon=True)
    t.start()
    time.sleep(1.0)

    print(__doc__)
    report(d)
    while True:
        try:
            cmd = input("> ").strip()
        except EOFError:
            break
        if not cmd:
            continue
        parts = cmd.split()
        try:
            if parts[0] == "q":
                break
            elif parts[0] == "s":
                report(d)
            elif parts[0] in ("p1", "p2"):
                i = int(parts[0][1]) - 1
                d.mocap_pos[i] = np.array([float(x) for x in parts[1:4]]) / 1000.0
                report(d)
            elif parts[0] in ("m1", "m2"):
                i = int(parts[0][1]) - 1
                d.mocap_pos[i] += np.array([float(x) for x in parts[1:4]]) / 1000.0
                report(d)
            else:
                print("命令: p1/p2 x y z | m1/m2 dx dy dz | s | q")
        except Exception as e:
            print("出错:", e)

    STATE["quit"] = True
    time.sleep(0.2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
