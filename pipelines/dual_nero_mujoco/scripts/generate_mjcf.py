#!/usr/bin/env python3
"""从 config/mount_layout.yaml 与松灵官方 NERO URDF 自动生成 MuJoCo MJCF 包络仿真场景。

特点:
- 运动学链 (origin xyz/rpy, axis, joint range)、质量与惯量全部直接解析自官方 URDF/Xacro;
- 几何体采用轻量化 box/cylinder/capsule 包络, 无需 150 MB 外部 STL/DAE 即可直接加载校验;
- 同时输出四角框式 (dual_nero_scene.xml) 与跨桌门字桥架 (dual_nero_bridge.xml) 两个场景。
"""
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parent.parent
CFG_PATH = ROOT / "config" / "mount_layout.yaml"
ASSET_ROOT = Path(os.environ.get("JCHENG_ASSET_ROOT", Path.home() / ".local/share/jcheng/assets"))
URDF_DIR = ASSET_ROOT / "nero" / "agx_arm_urdf-680fa925"  # scripts/fetch_nero_assets.sh
NERO_URDF = URDF_DIR / "nero" / "urdf" / "nero_description.urdf"
FLANGE_XACRO = URDF_DIR / "nero" / "urdf" / "nero_with_flange_description.xacro"
GRIPPER_URDF = URDF_DIR / "agx_gripper" / "urdf" / "agx_gripper_description.urdf"


def rpy_to_quat_wxyz(r: float, p: float, y: float):
    """URDF fixed-axis XYZ (R = Rz(y) Ry(p) Rx(r)) -> quaternion [w, x, y, z]."""
    cr, sr = math.cos(r * 0.5), math.sin(r * 0.5)
    cp, sp = math.cos(p * 0.5), math.sin(p * 0.5)
    cy, sy = math.cos(y * 0.5), math.sin(y * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y_ = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return (w, x, y_, z)


def fmt(vals, n=6):
    return " ".join(f"{v:.{n}f}" for v in vals)


def parse_link_inertial(link_el):
    inert = link_el.find("inertial")
    if inert is None:
        return None
    orig = inert.find("origin")
    xyz = [float(v) for v in orig.attrib.get("xyz", "0 0 0").split()]
    mass = float(inert.find("mass").attrib["value"])
    ia = inert.find("inertia").attrib
    full = [float(ia[k]) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
    return xyz, mass, full


def load_nero_chain():
    nero_root = ET.parse(NERO_URDF).getroot()
    links = {el.attrib["name"]: parse_link_inertial(el) for el in nero_root.findall("link")}
    joints = []
    for j in nero_root.findall("joint"):
        name = j.attrib["name"]
        if name == "world_to_base_link":
            continue
        orig = j.find("origin")
        xyz = [float(v) for v in orig.attrib.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in orig.attrib.get("rpy", "0 0 0").split()]
        ax = j.find("axis")
        axis = [float(v) for v in ax.attrib["xyz"].split()] if ax is not None else [0, 0, 1]
        lim = j.find("limit")
        rng = (float(lim.attrib["lower"]), float(lim.attrib["upper"])) if lim is not None else None
        eff = float(lim.attrib.get("effort", "100")) if lim is not None else 0.0
        joints.append({
            "name": name, "type": j.attrib["type"],
            "parent": j.find("parent").attrib["link"],
            "child": j.find("child").attrib["link"],
            "xyz": xyz, "rpy": rpy, "axis": axis, "range": rng, "effort": eff,
        })

    # Parse flange_link & flange_joint (strip xacro ns issues by regex/xml)
    flange_txt = FLANGE_XACRO.read_text(encoding="utf-8")
    flange_root = ET.fromstring(flange_txt)
    for el in flange_root.findall("link"):
        if el.attrib["name"] == "flange_link":
            links["flange_link"] = parse_link_inertial(el)
    for j in flange_root.findall("joint"):
        if j.attrib["name"] == "flange_joint":
            orig = j.find("origin")
            joints.append({
                "name": "flange_joint", "type": "fixed",
                "parent": "link7", "child": "flange_link",
                "xyz": [float(v) for v in orig.attrib["xyz"].split()],
                "rpy": [float(v) for v in orig.attrib["rpy"].split()],
                "axis": [0, 0, 1], "range": None, "effort": 0.0,
            })

    # Parse agx_gripper base & finger travel from standalone urdf
    grip_root = ET.parse(GRIPPER_URDF).getroot()
    for el in grip_root.findall("link"):
        if el.attrib["name"] in ("gripper_base", "gripper_link1", "gripper_link2"):
            links[el.attrib["name"]] = parse_link_inertial(el)
    joints.append({
        "name": "gripper_base_joint", "type": "fixed",
        "parent": "flange_link", "child": "gripper_base",
        "xyz": [0.0, 0.0, 0.006], "rpy": [0.0, 0.0, 0.0],
        "axis": [0, 0, 1], "range": None, "effort": 0.0,
    })
    return links, joints


# Simplified visual/collision envelope geoms in each link local frame (meters)
LINK_GEOMS = {
    "base_link": [
        ("box", "size=\"0.0475 0.040 0.010\" pos=\"-0.0075 0 0.010\"", "arm_dark"),
        ("cylinder", "size=\"0.036 0.038\" pos=\"0 0 0.048\"", "arm_light"),
        ("box", "size=\"0.014 0.026 0.016\" pos=\"-0.055 0 0.045\"", "arm_dark"),  # rear connector bulge
    ],
    "link1": [("cylinder", "size=\"0.034 0.045\" pos=\"0 0 0.000\"", "arm_light")],
    "link2": [
        ("capsule", "fromto=\"0 0 0 0 -0.310 0\" size=\"0.032\"", "arm_light"),
        ("cylinder", "size=\"0.036 0.040\" pos=\"0 0 0\"", "arm_accent"),
    ],
    "link3": [("cylinder", "size=\"0.031 0.040\" pos=\"0 0 -0.020\"", "arm_light")],
    "link4": [
        ("capsule", "fromto=\"0 0 0 0 -0.27001 0\" size=\"0.027\"", "arm_light"),
        ("cylinder", "size=\"0.031 0.036\" pos=\"0 0 0\"", "arm_accent"),
    ],
    "link5": [("cylinder", "size=\"0.026 0.035\" pos=\"0 0 -0.015\"", "arm_light")],
    "link6": [("cylinder", "size=\"0.024 0.025\" pos=\"0 0 0\"", "arm_accent")],
    "link7": [("cylinder", "size=\"0.020 0.012\" pos=\"0.012 0 -0.012\"", "arm_light")],
    "flange_link": [("cylinder", "size=\"0.026 0.004\" pos=\"0 0 -0.002\"", "arm_dark")],
    "gripper_base": [
        ("box", "size=\"0.032 0.040 0.032\" pos=\"0 0 0.032\"", "arm_dark"),
        ("box", "size=\"0.056 0.014 0.008\" pos=\"0 0 0.060\"", "arm_light"),
    ],
}


def build_arm_xml(prefix: str, base_xyz, base_rpy, links, joints, mat_accent: str):
    q = rpy_to_quat_wxyz(*base_rpy)
    child_joint = {j["child"]: j for j in joints}
    children = {}
    for j in joints:
        children.setdefault(j["parent"], []).append(j["child"])

    lines = []

    def emit_link(link_name: str, indent: str):
        j = child_joint.get(link_name)
        if link_name == "base_link":
            pos_str, quat_str = fmt(base_xyz), fmt(q)
        else:
            pos_str = fmt(j["xyz"])
            quat_str = fmt(rpy_to_quat_wxyz(*j["rpy"]))
        lines.append(f"{indent}<body name=\"{prefix}{link_name}\" pos=\"{pos_str}\" quat=\"{quat_str}\">")
        if j and j["type"] == "revolute":
            lo, hi = j["range"]
            lines.append(
                f"{indent}  <joint name=\"{prefix}{j["name"]}\" type=\"hinge\" "
                f"axis=\"{fmt(j["axis"], 3)}\" range=\"{lo:.5f} {hi:.5f}\" "
                f"damping=\"1.0\" armature=\"0.05\"/>"
            )
        inert = links.get(link_name)
        if inert:
            cxyz, mass, full = inert
            lines.append(
                f"{indent}  <inertial pos=\"{fmt(cxyz)}\" mass=\"{mass:.6f}\" "
                f"fullinertia=\"{fmt(full, 9)}\"/>"
            )
        for gi, (gtype, gattr, mat) in enumerate(LINK_GEOMS.get(link_name, [])):
            mname = mat_accent if mat == "arm_accent" else mat
            lines.append(f"{indent}  <geom name=\"{prefix}{link_name}_{gtype}_{gi}\" type=\"{gtype}\" {gattr} material=\"{mname}\"/>")

        if link_name == "gripper_base":
            # Add simplified two sliding fingers spanning Z ∈ [0.0615, 0.138] m (verified from gripper_link1.stl)
            lines.append(f"{indent}  <site name=\"{prefix}gripper_tip\" pos=\"0 0 0.138\" size=\"0.008\" rgba=\"0.95 0.35 0.25 1\"/>")
            for idx, sign in ((1, 1.0), (2, -1.0)):
                rng = "0 0.025" if sign > 0 else "-0.025 0"
                lines.append(f"{indent}  <body name=\"{prefix}gripper_finger{idx}\" pos=\"{sign*0.025:.4f} 0 0.09975\">")
                lines.append(f"{indent}    <joint name=\"{prefix}finger_slide{idx}\" type=\"slide\" axis=\"1 0 0\" range=\"{rng}\" damping=\"0.5\"/>")
                lines.append(f"{indent}    <inertial pos=\"0 0 0\" mass=\"0.025\" diaginertia=\"1.1e-5 5.4e-6 1.4e-5\"/>")
                lines.append(f"{indent}    <geom name=\"{prefix}finger{idx}_geom\" type=\"box\" size=\"0.008 0.013 0.03825\" material=\"arm_light\"/>")
                lines.append(f"{indent}  </body>")
            # Wrist camera nominal placeholder site (offset TBD)
            lines.append(f"{indent}  <site name=\"{prefix}wrist_cam_tbd\" pos=\"0 0.045 0.020\" size=\"0.007\" rgba=\"0.2 0.85 0.55 0.9\"/>")

        for ch in children.get(link_name, []):
            emit_link(ch, indent + "  ")
        lines.append(f"{indent}</body>")

    emit_link("base_link", "    ")
    return "\n".join(lines)


def build_gantry_xml(cfg, gantry_type: str):
    g = cfg["gantry"]
    prof = g["profile_size_m"]
    half = prof / 2.0
    z_bot = g["beam_bottom_z_m"]
    z_ctr = z_bot + half
    post_h = z_bot + prof
    post_zc = post_h / 2.0
    # 横梁位置和长度由立柱中心推出, 梁端止于立柱内侧面
    posts = g[gantry_type]["posts_xy_m"]
    x0, x1 = min(p[0] for p in posts), max(p[0] for p in posts)
    y0, y1 = min(p[1] for p in posts), max(p[1] for p in posts)
    xc, yc = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    xh, yh = (x1 - x0) / 2.0 - half, (y1 - y0) / 2.0 - half
    lines = []
    if gantry_type == "box_frame":
        for i, (px, py) in enumerate(posts):
            lines.append(f"    <geom name=\"gantry_post_{i}\" type=\"box\" pos=\"{px:.3f} {py:.3f} {post_zc:.3f}\" size=\"{half:.3f} {half:.3f} {post_zc:.3f}\" material=\"alu\"/>")
        lines.append(f"    <geom name=\"gantry_beam_y0\" type=\"box\" pos=\"{xc:.3f} {y0:.3f} {z_ctr:.3f}\" size=\"{xh:.3f} {half:.3f} {half:.3f}\" material=\"alu\"/>")
        lines.append(f"    <geom name=\"gantry_beam_y1\" type=\"box\" pos=\"{xc:.3f} {y1:.3f} {z_ctr:.3f}\" size=\"{xh:.3f} {half:.3f} {half:.3f}\" material=\"alu\"/>")
        lines.append(f"    <geom name=\"gantry_beam_x0\" type=\"box\" pos=\"{x0:.3f} {yc:.3f} {z_ctr:.3f}\" size=\"{half:.3f} {yh:.3f} {half:.3f}\" material=\"alu\"/>")
        lines.append(f"    <geom name=\"gantry_beam_x1\" type=\"box\" pos=\"{x1:.3f} {yc:.3f} {z_ctr:.3f}\" size=\"{half:.3f} {yh:.3f} {half:.3f}\" material=\"alu\"/>")
        for i, by in enumerate(g["box_frame"]["camera_beam_y_m"]):
            lines.append(f"    <geom name=\"gantry_cam_beam_{i}\" type=\"box\" pos=\"{xc:.3f} {by:.3f} {z_ctr:.3f}\" size=\"{xh:.3f} {half:.3f} {half:.3f}\" material=\"alu\"/>")
    else:
        beam_y = g["bridge"]["center_beam_y_m"]
        # 悬臂长度从主梁中心起算, 末端再加半个型材宽
        arm_half = g["bridge"]["cantilever_arm_length_m"] + half
        for i, (px, py) in enumerate(posts):
            lines.append(f"    <geom name=\"gantry_post_{i}\" type=\"box\" pos=\"{px:.3f} {py:.3f} {post_zc:.3f}\" size=\"{half:.3f} {half:.3f} {post_zc:.3f}\" material=\"alu\"/>")
        lines.append(f"    <geom name=\"gantry_main_beam\" type=\"box\" pos=\"{xc:.3f} {beam_y:.3f} {z_ctr:.3f}\" size=\"{xh:.3f} {half:.3f} {half:.3f}\" material=\"alu\"/>")
        lines.append(f"    <geom name=\"gantry_cantilever\" type=\"box\" pos=\"{xc:.3f} {beam_y:.3f} {z_ctr:.3f}\" size=\"{half:.3f} {arm_half:.3f} {half:.3f}\" material=\"alu\"/>")
    # Top camera placeholder bodies & sites
    for key in ("arm1_top_cam_nominal", "arm2_top_cam_nominal"):
        cx, cy, cz = cfg["cameras"][key]["xyz_m"]
        name = key.replace("_nominal", "")
        lines.append(f"    <geom name=\"{name}_body\" type=\"box\" pos=\"{cx:.3f} {cy:.3f} {cz:.3f}\" size=\"0.045 0.015 0.015\" material=\"cam\"/>")
        lines.append(f"    <site name=\"{name}_optical_tbd\" pos=\"{cx:.3f} {cy:.3f} {cz:.3f}\" size=\"0.012\" rgba=\"0.15 0.72 0.96 0.9\"/>")
    return "\n".join(lines)


def generate(gantry_type: str, out_path: Path):
    cfg = yaml.safe_load(CFG_PATH.read_text(encoding="utf-8"))
    links, joints = load_nero_chain()
    arm1 = build_arm_xml("arm1_", cfg["arms"]["arm1"]["base_xyz_m"], cfg["arms"]["arm1"]["base_rpy_rad"], links, joints, "arm1_accent")
    arm2 = build_arm_xml("arm2_", cfg["arms"]["arm2"]["base_xyz_m"], cfg["arms"]["arm2"]["base_rpy_rad"], links, joints, "arm2_accent")
    gantry = build_gantry_xml(cfg, gantry_type)

    tw, td, th = cfg["table"]["size_m"]
    tx, ty, tz = cfg["table"]["center_m"]
    rw, rd, rh = cfg["riser"]["size_m"]
    r1 = cfg["riser"]["arm1_center_m"]
    r2 = cfg["riser"]["arm2_center_m"]

    actuators = []
    for prefix in ("arm1_", "arm2_"):
        for j in joints:
            if j["type"] == "revolute":
                lo, hi = j["range"]
                actuators.append(f"    <position name=\"{prefix}{j["name"]}_act\" joint=\"{prefix}{j["name"]}\" kp=\"80\" ctrlrange=\"{lo:.5f} {hi:.5f}\"/>")


    excludes = []
    for p in ("arm1_", "arm2_"):
        # Static mounting contacts & concentric zero-offset intermediate links in NERO 7-DoF
        excludes.append(f'    <exclude body1="world" body2="{p}base_link"/>')
        excludes.append(f'    <exclude body1="{p}base_link" body2="{p}link1"/>')
        excludes.append(f'    <exclude body1="{p}link1" body2="{p}link2"/>')
        excludes.append(f'    <exclude body1="{p}link2" body2="{p}link3"/>')
        excludes.append(f'    <exclude body1="{p}link2" body2="{p}link4"/>')
        excludes.append(f'    <exclude body1="{p}link3" body2="{p}link4"/>')
        excludes.append(f'    <exclude body1="{p}link4" body2="{p}link5"/>')
        excludes.append(f'    <exclude body1="{p}link4" body2="{p}link6"/>')
        excludes.append(f'    <exclude body1="{p}link4" body2="{p}link7"/>')
        excludes.append(f'    <exclude body1="{p}link4" body2="{p}flange_link"/>')
        excludes.append(f'    <exclude body1="{p}link5" body2="{p}link6"/>')
        excludes.append(f'    <exclude body1="{p}link5" body2="{p}link7"/>')
        excludes.append(f'    <exclude body1="{p}link5" body2="{p}flange_link"/>')
        excludes.append(f'    <exclude body1="{p}link6" body2="{p}link7"/>')
        excludes.append(f'    <exclude body1="{p}link6" body2="{p}flange_link"/>')
        excludes.append(f'    <exclude body1="{p}link7" body2="{p}flange_link"/>')
        excludes.append(f'    <exclude body1="{p}flange_link" body2="{p}gripper_base"/>')
        excludes.append(f'    <exclude body1="{p}gripper_base" body2="{p}gripper_finger1"/>')
        excludes.append(f'    <exclude body1="{p}gripper_base" body2="{p}gripper_finger2"/>')
    exclude_xml = "\n".join(excludes)

    xml = f"""<?xml version="1.0" encoding="utf-8"?>
<!-- Auto-generated by scripts/generate_mjcf.py from config/mount_layout.yaml and agilexrobotics/agx_arm_urdf -->
<!-- Gantry variant: {gantry_type} | Alignment: Scheme A (riser h = 12 mm, J1 at Y = 57.5 / 1142.5 mm) -->
<mujoco model="dual_nero_{gantry_type}">
  <compiler angle="radian" coordinate="local" inertiafromgeom="false"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>

  <asset>
    <material name="table_mat" rgba="0.33 0.35 0.39 1"/>
    <material name="riser_mat" rgba="0.72 0.76 0.80 1"/>
    <material name="alu" rgba="0.63 0.67 0.72 0.92"/>
    <material name="cam" rgba="0.14 0.17 0.22 1"/>
    <material name="arm_light" rgba="0.86 0.88 0.91 1"/>
    <material name="arm_dark" rgba="0.22 0.25 0.30 1"/>
    <material name="arm1_accent" rgba="0.20 0.56 0.92 1"/>
    <material name="arm2_accent" rgba="0.93 0.50 0.19 1"/>
  </asset>

  <worldbody>
    <light pos="0.600 0.600 2.400" dir="0 0 -1" diffuse="0.85 0.85 0.85"/>
    <light pos="-0.600 -0.600 1.800" dir="0.5 0.5 -0.7" diffuse="0.45 0.45 0.48"/>

    <!-- Worktable: 1200 x 1200 x 235 mm, top at Z=0 -->
    <geom name="table" type="box" pos="{tx:.4f} {ty:.4f} {tz:.4f}" size="{tw/2:.4f} {td/2:.4f} {th/2:.4f}" material="table_mat"/>
    <!-- Midline reference strip (Y=0.600 m) -->
    <geom name="midline_ref" type="box" pos="0.600 0.600 0.0005" size="0.595 0.003 0.0005" contype="0" conaffinity="0" rgba="0.95 0.80 0.25 0.85"/>
    <!-- Overlap warning zone (±212.5 mm about Y=0.600 m for tip-to-tip reach with agx_gripper) -->
    <geom name="overlap_zone" type="box" pos="0.600 0.600 0.0003" size="0.580 0.2125 0.0003" contype="0" conaffinity="0" rgba="0.92 0.28 0.24 0.16"/>

    <!-- Risers: 260 x 100 x 12 mm -->
    <geom name="arm1_riser" type="box" pos="{r1[0]:.4f} {r1[1]:.4f} {r1[2]:.4f}" size="{rw/2:.4f} {rd/2:.4f} {rh/2:.4f}" material="riser_mat"/>
    <geom name="arm2_riser" type="box" pos="{r2[0]:.4f} {r2[1]:.4f} {r2[2]:.4f}" size="{rw/2:.4f} {rd/2:.4f} {rh/2:.4f}" material="riser_mat"/>

    <!-- World frame origin marker -->
    <site name="world_origin" pos="0 0 0" size="0.015" rgba="1 1 1 0.9"/>

    <!-- Gantry ({gantry_type}) -->
{gantry}

    <!-- Arm 1 (AgileX NERO 7-DoF + agx_gripper) -->
{arm1}

    <!-- Arm 2 (AgileX NERO 7-DoF + agx_gripper) -->
{arm2}
  </worldbody>

  <contact>
{exclude_xml}
  </contact>

  <actuator>
{chr(10).join(actuators)}
  </actuator>
</mujoco>
"""
    out_path.write_text(xml, encoding="utf-8")
    print(f"Wrote {out_path} ({len(xml)} bytes)")


if __name__ == "__main__":
    generate("box_frame", ROOT / "sim" / "mjcf" / "dual_nero_scene.xml")
    generate("bridge", ROOT / "sim" / "mjcf" / "dual_nero_bridge.xml")
