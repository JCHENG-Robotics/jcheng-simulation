#!/usr/bin/env python3
"""在 MuJoCo 物理引擎中对双臂 AgileX NERO + agx_gripper 场景执行:
1. 动力学/伺服仿真测试 (零位保持 / 俯抓工作姿态 / 水平对伸真实互撞)
2. 全限位批量碰撞扫描 (单臂自碰撞 / 臂-桌板-垫板 / 臂-顶架-顶相机 / 双臂互撞)
3. 四角框式 (box_frame) 与门字桥架 (bridge) 碰撞率对比
4. 安全 Y_world 软限位边界与最小顶架高度建议

输出:
  docs/sim_collision_report.json
  docs/sim_collision_report.md
"""
import json
import math
import time
from collections import Counter
from pathlib import Path
import numpy as np
import mujoco

ROOT = Path(__file__).resolve().parent.parent
SCENES = {
    "box_frame": ROOT / "sim" / "mjcf" / "dual_nero_scene.xml",
    "bridge": ROOT / "sim" / "mjcf" / "dual_nero_bridge.xml",
}


def get_arm_joint_ids(model, prefix):
    jnames = [f"{prefix}joint{i}" for i in range(1, 8)]
    jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in jnames]
    qpos_adr = [int(model.jnt_qposadr[j]) for j in jids]
    qrange = np.array([model.jnt_range[j] for j in jids], dtype=float)
    aids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{prefix}joint{i}_act") for i in range(1, 8)]
    return jids, qpos_adr, qrange, aids


def geom_group_name(name: str) -> str:
    # 顶部相机名为 arm1_top_cam_body / arm2_top_cam_body, 必须先于手臂前缀判断
    if "top_cam" in name:
        return "top_cam"
    if name.startswith("arm1_"):
        return "arm1"
    if name.startswith("arm2_"):
        return "arm2"
    if name.startswith("gantry_"):
        return "gantry"
    if name == "table":
        return "table"
    return "env"


def classify_contact(g1: str, g2: str) -> str:
    c1, c2 = geom_group_name(g1), geom_group_name(g2)
    pair = tuple(sorted([c1, c2]))
    if pair == ("arm1", "arm1") or pair == ("arm2", "arm2"):
        return "self_collision"
    if pair == ("arm1", "arm2"):
        return "arm_arm"
    if ("arm1" in pair or "arm2" in pair) and "gantry" in pair:
        return "arm_gantry"
    if ("arm1" in pair or "arm2" in pair) and "top_cam" in pair:
        return "arm_top_cam"
    if ("arm1" in pair or "arm2" in pair) and "table" in pair:
        return "arm_table"
    return "other"


def is_ignored_env_contact(g1: str, g2: str) -> bool:
    """Ignore static base/riser resting contacts that are fixed in hardware."""
    pair = {g1, g2}
    for prefix in ("arm1_", "arm2_"):
        if f"{prefix}riser" in pair and any(x.startswith(f"{prefix}base_link") for x in pair):
            return True
        if f"{prefix}riser" in pair and "table" in pair:
            return True
        # Ignore base_link resting on its own riser or link1 adjacent housing artifact
        if any(x.startswith(f"{prefix}base_link") for x in pair) and "table" in pair:
            return True
    # Ignore finger1/finger2 touching gripper_base mount housing if capsule overlaps
    for prefix in ("arm1_", "arm2_"):
        if any(x.startswith(f"{prefix}finger") for x in pair) and any(x.startswith(f"{prefix}gripper_base") for x in pair):
            return True
    return False


def collect_contacts(model, data):
    hits = []
    for i in range(data.ncon):
        c = data.contact[i]
        g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1) or f"geom{c.geom1}"
        g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2) or f"geom{c.geom2}"
        if is_ignored_env_contact(g1, g2):
            continue
        if c.dist < 0.0:
            force = np.zeros(6)
            mujoco.mj_contactForce(model, data, i, force)
            hits.append({
                "g1": g1, "g2": g2,
                "cat": classify_contact(g1, g2),
                "dist_mm": float(c.dist * 1000.0),
                "pos_mm": [float(v * 1000.0) for v in c.pos],
                "fn_N": float(abs(force[0])),
            })
    return hits


def run_dynamic_scenario(model, name: str, q1_target, q2_target, duration_s: float = 2.0):
    data = mujoco.MjData(model)
    _, qadr1, _, aids1 = get_arm_joint_ids(model, "arm1_")
    _, qadr2, _, aids2 = get_arm_joint_ids(model, "arm2_")
    s1 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "arm1_gripper_tip")
    s2 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "arm2_gripper_tip")

    mujoco.mj_resetData(model, data)
    for k in range(7):
        data.ctrl[aids1[k]] = q1_target[k]
        data.ctrl[aids2[k]] = q2_target[k]
    steps = int(round(duration_s / model.opt.timestep))
    max_pen_mm = 0.0
    max_fn_N = 0.0
    first_hit_t = None
    cats = Counter()
    pairs = Counter()
    has_nan = False

    for step in range(steps):
        mujoco.mj_step(model, data)
        if not np.all(np.isfinite(data.qpos)) or not np.all(np.isfinite(data.qvel)):
            has_nan = True
            break
        if step % 10 == 0 or step == steps - 1:
            hits = collect_contacts(model, data)
            for h in hits:
                cats[h["cat"]] += 1
                pairs[f"{h["g1"]} <-> {h["g2"]}"] += 1
                if h["dist_mm"] < max_pen_mm:
                    max_pen_mm = h["dist_mm"]
                if h["fn_N"] > max_fn_N:
                    max_fn_N = h["fn_N"]
                if first_hit_t is None:
                    first_hit_t = round(float(data.time), 3)

    q1_end = np.array([data.qpos[a] for a in qadr1])
    q2_end = np.array([data.qpos[a] for a in qadr2])
    err1_deg = float(np.degrees(np.max(np.abs(q1_end - np.array(q1_target)))))
    err2_deg = float(np.degrees(np.max(np.abs(q2_end - np.array(q2_target)))))
    tip1_mm = [round(float(v * 1000.0), 2) for v in data.site_xpos[s1]]
    tip2_mm = [round(float(v * 1000.0), 2) for v in data.site_xpos[s2]]
    final_hits = collect_contacts(model, data)

    return {
        "scenario": name,
        "duration_s": duration_s,
        "steps": steps,
        "stable_no_nan": not has_nan,
        "steady_max_joint_err_deg": {"arm1": round(err1_deg, 3), "arm2": round(err2_deg, 3)},
        "final_tip_mm": {"arm1": tip1_mm, "arm2": tip2_mm},
        "tip_distance_mm": round(float(np.linalg.norm(data.site_xpos[s1] - data.site_xpos[s2]) * 1000.0), 2),
        "first_contact_t_s": first_hit_t,
        "max_penetration_mm": round(max_pen_mm, 3),
        "max_contact_force_N": round(max_fn_N, 2),
        "contact_categories": dict(cats),
        "top_contact_pairs": pairs.most_common(6),
        "final_active_contacts": len(final_hits),
    }


def run_random_scan(model, n_samples: int = 5000, seed: int = 42):
    rng = np.random.default_rng(seed)
    data = mujoco.MjData(model)
    _, qadr1, qr1, _ = get_arm_joint_ids(model, "arm1_")
    _, qadr2, qr2, _ = get_arm_joint_ids(model, "arm2_")
    s1 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "arm1_gripper_tip")
    s2 = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "arm2_gripper_tip")

    cat_sample_hits = Counter()
    pair_counts = Counter()
    max_z_arm1_mm = 0.0
    max_y_arm1_mm = 0.0
    min_y_arm2_mm = 1200.0
    arm_arm_min_y1 = 1e9  # smallest tip1 Y when arm-arm collision occurs
    arm_arm_max_y2 = -1e9
    gantry_hit_examples = []
    self_hit_examples = []
    safe_midline_samples = 0
    safe_midline_collisions = 0
    midline_margin_m = 0.030  # 30 mm buffer each side -> Y1 <= 0.570, Y2 >= 0.630

    for idx in range(n_samples):
        q1 = rng.uniform(qr1[:, 0], qr1[:, 1])
        q2 = rng.uniform(qr2[:, 0], qr2[:, 1])
        mujoco.mj_resetData(model, data)
        for k in range(7):
            data.qpos[qadr1[k]] = q1[k]
            data.qpos[qadr2[k]] = q2[k]
        mujoco.mj_forward(model, data)

        t1 = data.site_xpos[s1]
        t2 = data.site_xpos[s2]
        max_z_arm1_mm = max(max_z_arm1_mm, float(t1[2] * 1000.0))
        max_y_arm1_mm = max(max_y_arm1_mm, float(t1[1] * 1000.0))
        min_y_arm2_mm = min(min_y_arm2_mm, float(t2[1] * 1000.0))

        hits = collect_contacts(model, data)
        seen_cats = set()
        for h in hits:
            cat = h["cat"]
            seen_cats.add(cat)
            pair_counts[f"[{cat}] {h["g1"]} <-> {h["g2"]}"] += 1
            if cat == "arm_arm":
                arm_arm_min_y1 = min(arm_arm_min_y1, float(t1[1] * 1000.0))
                arm_arm_max_y2 = max(arm_arm_max_y2, float(t2[1] * 1000.0))
            if cat in ("arm_gantry", "arm_top_cam") and len(gantry_hit_examples) < 3:
                gantry_hit_examples.append({
                    "pair": f"{h["g1"]} <-> {h["g2"]}",
                    "dist_mm": round(h["dist_mm"], 2),
                    "pos_mm": [round(v, 1) for v in h["pos_mm"]],
                })
            if cat == "self_collision" and len(self_hit_examples) < 5:
                self_hit_examples.append({
                    "pair": f"{h["g1"]} <-> {h["g2"]}",
                    "dist_mm": round(h["dist_mm"], 2),
                })

        for c in seen_cats:
            cat_sample_hits[c] += 1

        # Check midline soft limit rule (check BOTH tip & wrist sphere center approximated by tip here)
        if t1[1] <= 0.600 - midline_margin_m and t2[1] >= 0.600 + midline_margin_m:
            safe_midline_samples += 1
            if "arm_arm" in seen_cats:
                safe_midline_collisions += 1

    # Also test exact extreme sweep along joint2 with q4=0 (checking overhead clearance & reach)
    sweep_max_z = 0.0
    sweep_gantry_hits = 0
    sweep_cam_hits = 0
    for q2 in np.linspace(qr1[1, 0], qr1[1, 1], 181):
        mujoco.mj_resetData(model, data)
        data.qpos[qadr1[1]] = q2
        data.qpos[qadr2[1]] = q2
        mujoco.mj_forward(model, data)
        sweep_max_z = max(sweep_max_z, float(data.site_xpos[s1][2] * 1000.0))
        hits = collect_contacts(model, data)
        if any(h["cat"] == "arm_gantry" for h in hits):
            sweep_gantry_hits += 1
        if any(h["cat"] == "arm_top_cam" for h in hits):
            sweep_cam_hits += 1

    return {
        "n_samples": n_samples,
        "collision_sample_rates_pct": {k: round(v * 100.0 / n_samples, 2) for k, v in sorted(cat_sample_hits.items())},
        "collision_sample_counts": dict(sorted(cat_sample_hits.items())),
        "top_pairs": pair_counts.most_common(12),
        "workspace_extremes_mm": {
            "arm1_max_z_tip": round(max_z_arm1_mm, 2),
            "arm1_max_y_tip": round(max_y_arm1_mm, 2),
            "arm2_min_y_tip": round(min_y_arm2_mm, 2),
            "q2_sweep_max_z_tip": round(sweep_max_z, 2),
        },
        "q2_sweep_hits": {"gantry": sweep_gantry_hits, "top_cam": sweep_cam_hits},
        "arm_arm_earliest_tip_y_mm": {
            "arm1_min_y_on_hit": round(arm_arm_min_y1, 2) if arm_arm_min_y1 < 1e8 else None,
            "arm2_max_y_on_hit": round(arm_arm_max_y2, 2) if arm_arm_max_y2 > -1e8 else None,
        },
        "midline_30mm_tip_rule": {
            "eligible_samples": safe_midline_samples,
            "arm_arm_collisions_despite_rule": safe_midline_collisions,
        },
        "gantry_hit_examples": gantry_hit_examples,
        "self_hit_examples": self_hit_examples,
    }


def main():
    t0 = time.time()
    print(f"MuJoCo version: {mujoco.__version__}")
    report = {
        "mujoco_version": mujoco.__version__,
        "scenes": {},
    }

    poses = {
        "zero_vertical": ([0.0] * 7, [0.0] * 7),
        "work_grasp": ([0.0, -0.45, 2.70, 1.75, 1.57, 0.80, 0.0], [0.0, -0.45, 2.70, 1.75, 1.57, 0.80, 0.0]),
        "horizontal_reach_collision": ([0.0, -1.5708, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0, -1.5708, 0.0, 0.0, 0.0, 0.0, 0.0]),
    }

    for sname, spath in SCENES.items():
        print(f"\n=== Scene: {sname} ({spath.name}) ===")
        model = mujoco.MjModel.from_xml_path(str(spath))
        print(f"  nq={model.nq}, nv={model.nv}, nu={model.nu}, ngeom={model.ngeom}, nbody={model.nbody}")
        dyn = []
        for pname, (q1, q2) in poses.items():
            res = run_dynamic_scenario(model, pname, q1, q2, duration_s=2.0)
            dyn.append(res)
            print(f"  [dyn] {pname:28s}: stable={res["stable_no_nan"]}, err_deg={res["steady_max_joint_err_deg"]}, "
                  f"tip_dist={res["tip_distance_mm"]} mm, max_pen={res["max_penetration_mm"]} mm, "
                  f"max_fn={res["max_contact_force_N"]} N, cats={res["contact_categories"]}")

        scan = run_random_scan(model, n_samples=10000, seed=42)
        print(f"  [scan 10000] rates(%): {scan["collision_sample_rates_pct"]}")
        print(f"  [scan 10000] extremes: {scan["workspace_extremes_mm"]}")
        print(f"  [scan 10000] q2_sweep_hits: {scan["q2_sweep_hits"]}, midline_30mm_tip_rule: {scan["midline_30mm_tip_rule"]}")

        report["scenes"][sname] = {
            "xml_path": str(spath.relative_to(ROOT)),
            "nq": int(model.nq), "nv": int(model.nv), "nu": int(model.nu),
            "ngeom": int(model.ngeom), "nbody": int(model.nbody),
            "total_mass_kg": round(float(np.sum(model.body_mass)), 4),
            "dynamic_scenarios": dyn,
            "collision_scan": scan,
        }

    report["elapsed_s"] = round(time.time() - t0, 2)
    out_json = ROOT / "docs" / "sim_collision_report.json"
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    # Write concise Markdown summary
    md = [
        "# 双臂 AgileX NERO + `agx_gripper` MuJoCo 物理仿真与自碰撞扫描报告",
        "",
        f"- **MuJoCo 版本**：`{report["mujoco_version"]}`",
        f"- **运行时长**：`{report["elapsed_s"]} s`",
        "- **场景模型**：`sim/mjcf/dual_nero_scene.xml`（四角框式 `box_frame`）与 `sim/mjcf/dual_nero_bridge.xml`（门字桥架 `bridge`）",
        "- **注意**：碰撞体为基于官方 URDF 尺寸构建的轻量化包络（`box`/`cylinder`/`capsule`），结果适合做安装净空、双臂重叠与软限位规划验证；精密贴身避障建议后续导入官方 STL/convex-hull 复核。",
        "",
        "## 1. 动力学仿真测试（`mj_step`, `dt=0.002s`, `2.0s`）",
        "",
        "| 场景 | 测试工况 | 稳定无 NaN | 最大稳态关节误差 (deg) | 指尖间距 (mm) | 最大穿透 (mm) | 最大接触力 (N) | 碰撞类别 |",
        "| :--- | :--- | :---: | :---: | ---: | ---: | ---: | :--- |",
    ]
    for sname, sdata in report["scenes"].items():
        for d in sdata["dynamic_scenarios"]:
            e = max(d["steady_max_joint_err_deg"].values())
            cats = ", ".join(f"{k}:{v}" for k, v in d["contact_categories"].items()) or "无"
            md.append(f"| `{sname}` | `{d["scenario"]}` | {'是' if d['stable_no_nan'] else '否'} | {e:.3f} | {d["tip_distance_mm"]:.1f} | {d["max_penetration_mm"]:.2f} | {d["max_contact_force_N"]:.1f} | {cats} |")

    md += [
        "",
        "## 2. 全限位批量碰撞扫描（10,000 组随机双臂姿态 + 181 点 `q2` 扫掠）",
        "",
        "| 指标 | 四角框式 (`box_frame`) | 门字桥架 (`bridge`) |",
        "| :--- | ---: | ---: |",
    ]
    bf = report["scenes"]["box_frame"]["collision_scan"]
    br = report["scenes"]["bridge"]["collision_scan"]
    all_cats = sorted(set(bf["collision_sample_rates_pct"]) | set(br["collision_sample_rates_pct"]))
    for c in all_cats:
        md.append(f"| 碰撞率 `{c}` (%) | {bf["collision_sample_rates_pct"].get(c, 0.0):.2f}% | {br["collision_sample_rates_pct"].get(c, 0.0):.2f}% |")
    md.append(f"| `q2` 极值扫掠撞顶架次数 | {bf["q2_sweep_hits"]["gantry"]} | {br["q2_sweep_hits"]["gantry"]} |")
    md.append(f"| `q2` 极值扫掠撞顶相机次数 | {bf["q2_sweep_hits"]["top_cam"]} | {br["q2_sweep_hits"]["top_cam"]} |")
    md.append(f"| 随机采样指尖最大 `Z` (mm) | {bf["workspace_extremes_mm"]["arm1_max_z_tip"]:.2f} | {br["workspace_extremes_mm"]["arm1_max_z_tip"]:.2f} |")
    md.append(f"| `q2` 扫掠指尖最大 `Z` (mm) | {bf["workspace_extremes_mm"]["q2_sweep_max_z_tip"]:.2f} | {br["workspace_extremes_mm"]["q2_sweep_max_z_tip"]:.2f} |")
    md.append(f"| 臂-臂互撞时 `arm1` 最小指尖 `Y` (mm) | {bf["arm_arm_earliest_tip_y_mm"]["arm1_min_y_on_hit"]} | {br["arm_arm_earliest_tip_y_mm"]["arm1_min_y_on_hit"]} |")
    md.append(f"| 仅限指尖 `Y1≤570 / Y2≥630` 样本数 | {bf["midline_30mm_tip_rule"]["eligible_samples"]} | {br["midline_30mm_tip_rule"]["eligible_samples"]} |")
    md.append(f"| 上述规则下仍发生互撞数 | {bf["midline_30mm_tip_rule"]["arm_arm_collisions_despite_rule"]} | {br["midline_30mm_tip_rule"]["arm_arm_collisions_despite_rule"]} |")

    md += ["", "## 3. 高频碰撞几何对 Top 12（四角框式 `box_frame`）", ""]
    for pair, cnt in bf["top_pairs"]:
        md.append(f"- `{pair}`：{cnt} 次")

    out_md = ROOT / "docs" / "sim_collision_report.md"
    out_md.write_text("\n".join(md) + "\n", encoding="utf-8")
    print(f"\nSaved {out_json} and {out_md} in {report["elapsed_s"]}s")


if __name__ == "__main__":
    main()
