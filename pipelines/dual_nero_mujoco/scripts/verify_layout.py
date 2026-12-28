#!/usr/bin/env python3
"""校验 config/mount_layout.yaml、URDF/Xacro 与生成的 MJCF 一致性及空间约束。"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
cfg = yaml.safe_load((ROOT / "config" / "mount_layout.yaml").read_text(encoding="utf-8"))


def rot_rpy(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr],
    ])


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def main():
    # 1. Verify arm base transforms & mounting holes
    rw, rd, rh = cfg["riser"]["size_m"]
    bxmin, bxmax = cfg["base_plate_geometry"]["footprint_x_range_m"]
    bymin, bymax = cfg["base_plate_geometry"]["footprint_y_range_m"]
    holes_local = cfg["base_plate_geometry"]["mounting_holes_local_m"]

    print("=== 1. 底座外框与 M5 孔位核验 (方案 A) ===")
    base_Ts = {}
    for arm_name, rc in [("arm1", cfg["riser"]["arm1_center_m"]), ("arm2", cfg["riser"]["arm2_center_m"])]:
        a = cfg["arms"][arm_name]
        T = make_T(rot_rpy(*a["base_rpy_rad"]), np.array(a["base_xyz_m"]))
        base_Ts[arm_name] = T
        corners = np.array([[bxmin, bymin, 0, 1], [bxmax, bymin, 0, 1], [bxmin, bymax, 0, 1], [bxmax, bymax, 0, 1]]).T
        wc = (T @ corners)[:3].T
        rx0, rx1 = rc[0] - rw/2, rc[0] + rw/2
        ry0, ry1 = rc[1] - rd/2, rc[1] + rd/2
        inside = (wc[:, 0].min() >= rx0) and (wc[:, 0].max() <= rx1) and (wc[:, 1].min() >= ry0) and (wc[:, 1].max() <= ry1)
        print(f"  {arm_name}: base_xyz_mm={[round(v*1000,2) for v in a["base_xyz_m"]]}, "
              f"footprint X=[{wc[:,0].min()*1000:.1f},{wc[:,0].max()*1000:.1f}] Y=[{wc[:,1].min()*1000:.1f},{wc[:,1].max()*1000:.1f}] mm, "
              f"inside_riser={inside}")
        assert inside, f"{arm_name} footprint outside riser!"
        for (lx, ly), (ey_x, ey_y) in zip(holes_local, a["mounting_holes_world_m"]):
            wp = (T @ np.array([lx, ly, 0, 1]))[:2]
            err = np.linalg.norm(wp - np.array([ey_x, ey_y]))
            assert err < 1e-6, f"{arm_name} hole mismatch: {wp} vs {(ey_x, ey_y)}"
        print(f"    4xM5 holes match YAML (<1e-6 m), riser edge margin Y_min={(wc[:,1].min()-ry0)*1000:.2f} mm, Y_max={(ry1-wc[:,1].max())*1000:.2f} mm")

    # 2. Verify relative transform T_base1_base2
    T12 = np.linalg.inv(base_Ts["arm1"]) @ base_Ts["arm2"]
    dist_mm = np.linalg.norm(T12[:3, 3]) * 1000
    print(f"\n=== 2. 双臂相对位姿 T_base1_base2 ===")
    print(f"  translation_mm = {[round(v*1000, 3) for v in T12[:3, 3]]} (dist = {dist_mm:.2f} mm)")

    # 3. Verify clearances from official URDF/STL constants
    z_base_mm = max(cfg["arms"][a]["base_xyz_m"][2] for a in ("arm1", "arm2")) * 1000  # 取较高的一台
    max_tip_z_mm = z_base_mm + 893.01  # gripper_tip Z=138+6+749.01
    shoulder_to_tip_mm = 755.01
    beam_bot_mm = cfg["gantry"]["beam_bottom_z_m"] * 1000
    # 相机中心高度取自配置, 减去 15 mm 半个相机高
    cam_bot_mm = min(cfg["cameras"][f"{a}_top_cam_nominal"]["xyz_m"][2] for a in ("arm1", "arm2")) * 1000 - 15.0
    overlap_mm = 2 * shoulder_to_tip_mm - dist_mm
    print(f"\n=== 3. 净空与重叠分析 ===")
    print(f"  竖直全伸指尖最高 Z       = {max_tip_z_mm:.2f} mm")
    print(f"  顶架横梁底面 Z           = {beam_bot_mm:.2f} mm (净空 {beam_bot_mm - max_tip_z_mm:.2f} mm)")
    print(f"  顶相机底面参考 Z         = {cam_bot_mm:.2f} mm (净空 {cam_bot_mm - max_tip_z_mm:.2f} mm)")
    print(f"  带夹爪指尖最大理论重叠   = {overlap_mm:.2f} mm (关于 Y=600 对称 ±{overlap_mm/2:.2f} mm)")
    assert beam_bot_mm > max_tip_z_mm + 50, "Gantry beam clearance < 50 mm!"
    assert cam_bot_mm > max_tip_z_mm + 50, "Top camera clearance < 50 mm!"

    # 4. Verify XML syntax of URDF/Xacro and both MJCF files
    print(f"\n=== 4. XML 语法校验 ===")
    for p in [
        ROOT / "sim" / "urdf" / "dual_nero_scene.urdf.xacro",
        ROOT / "sim" / "mjcf" / "dual_nero_scene.xml",
        ROOT / "sim" / "mjcf" / "dual_nero_bridge.xml",
    ]:
        tree = ET.parse(p)
        print(f"  OK {p.relative_to(ROOT)} (root=<{tree.getroot().tag}>)")

    # 5. Cross-check both gripper_tip FKs inside MJCF equal URDF zero pose above the configured base
    mj = ET.parse(ROOT / "sim" / "mjcf" / "dual_nero_scene.xml").getroot()

    def quat_to_mat(q):
        w, x, y, z = q
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
            [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
            [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)],
        ])

    print(f"\n=== 5. MJCF 零位 FK 交叉校验 ===")
    for arm in ("arm1", "arm2"):
        T = np.eye(4)
        node = mj.find(f"./worldbody/body[@name='{arm}_base_link']")
        while True:
            pos = [float(v) for v in node.attrib["pos"].split()]
            quat = [float(v) for v in node.attrib["quat"].split()]
            T = T @ make_T(quat_to_mat(quat), np.array(pos))
            if node.attrib["name"] == f"{arm}_gripper_base":
                break
            node = node.find("./body")
        tip_site = node.find(f"./site[@name='{arm}_gripper_tip']")
        spos = [float(v) for v in tip_site.attrib["pos"].split()]
        tip_w = (T @ np.array(spos + [1.0]))[:3]
        expected = np.array(cfg["arms"][arm]["base_xyz_m"]) + [0.0, 0.0, 0.89301]
        print(f"  {arm}_gripper_tip world = {[round(v*1000, 2) for v in tip_w]} mm (期望 {[round(v*1000, 2) for v in expected]})")
        assert np.linalg.norm(tip_w - expected) < 1e-4, f"{arm} scene does not match the layout file!"

    print("\nALL CHECKS PASSED.")


if __name__ == "__main__":
    main()
