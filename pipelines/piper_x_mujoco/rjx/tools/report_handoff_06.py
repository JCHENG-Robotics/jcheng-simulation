"""Verify complete handoff batches and rebuild the plan 06 table from results."""
from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path

from eval_pi05_kit import write_json
from handoff_pi05_kit import CONTROLS, STAGES
from pi05_offline_check import ROOT, safe_runtime

STAGE_LABELS = dict(S0="开局", S1="伸手途中", S2="盒子旁", S3="刚夹起", S4="框上方")
FAIL_LABELS = dict(
    never_closed="没有发出合爪指令", left_before_close="靠近过，合爪前已移开",
    closed_without_pick="发出合爪指令，够到过但没夹起",
    closed_out_of_reach="发出合爪指令，但始终没够到",
    never_reached="没够到", reached_without_pick="够到但没夹起",
    dropped="搬运中失去夹持或掉到桌下", still_holding="结束时仍夹着",
    tipped="结束时侧翻", outside_goal="结束时在框外", other="其余未放好",
)
BAD_LABELS = dict(box_drift_over_5_mm="盒子移动超过 5 毫米", hold_changed="夹持状态变化")


def read_json(path):
    return json.loads(path.read_text())


def read_batch(out, stage, k, frames):
    sub = out / f"{stage}_k{k}"
    payload = read_json(sub / "results.json")
    rows = payload["results"]
    controls = CONTROLS if k == 50 else ("model",)
    expected = {(int(ep), frm, control, seed) for ep, frm in frames.items()
                for control in controls for seed in ((0, 1) if control == "model" else (None,))}
    actual = {(r["source_episode"], r["source_frame"], r["control"], r["seed_index"]) for r in rows}
    assert expected == actual and len(rows) == len(expected)
    assert all(r["stage"] == stage and r["status"] in ("ok", "bad_start") for r in rows)
    assert all(r["exec_steps"] == (k if r["control"] == "model" else None) for r in rows)
    assert payload["error_count"] == 0
    return rows, dict(path=sub.name, wall_seconds=payload["wall_seconds"],
                      source_config_sha256=payload["source_config_sha256"])


def collect(out, stages, include_k10):
    plan = read_json(out / "stage_plan.json")
    rows, batches, starts, seeds = [], [], {}, {}
    for stage in stages:
        for k in (50, 10) if include_k10 and stage in ("S1", "S2") else (50,):
            batch, source = read_batch(out, stage, k, plan[stage]["source_frames"])
            batches.append(source)
            for r in batch:
                start_key = (stage, r["source_episode"])
                start = (r["status"], r["settle"])
                assert starts.setdefault(start_key, start) == start, start_key
                if r["control"] == "model":
                    key = (*start_key, r["seed_index"])
                    assert seeds.setdefault(key, r["noise_seed"]) == r["noise_seed"], key
                rows.append(dict(r, batch=source["path"]))
    identities = [b["source_config_sha256"] for b in batches]
    assert all(identity == identities[0] for identity in identities[1:])
    return dict(results=rows, batches=batches,
                total=len(rows), completed=sum(r["status"] == "ok" for r in rows),
                bad_start=sum(r["status"] == "bad_start" for r in rows),
                error_count=0)


def count(rows, keys):
    valid = [r for r in rows if r["status"] == "ok"]
    return " / ".join(f"{sum(r[key] for r in valid)}/{len(valid)}" for key in keys)


def select_videos(rows, stage):
    valid = [r for r in rows if r["stage"] == stage and r["status"] == "ok"]
    model = [r for r in valid if r["control"] == "model" and r["exec_steps"] == 50]
    human = [r for r in valid if r["control"] == "human"]
    successes = [r for r in model if r["placed"]]
    failures = [r for r in model if not r["placed"]]
    if successes and failures:
        chosen = [successes[0], failures[0]]
    else:
        first, *others = model
        chosen = [first, next(r for r in others if r["source_episode"] != first["source_episode"])]
    reference = next((r for r in human if r["source_episode"] == chosen[-1]["source_episode"]
                      and r["placed"]), None)
    if reference is None:
        reference = next((r for r in human if r["placed"]), human[0])
    return [*chosen, reference]


def render_all(out, payload):
    from eval_kit_videos import render_videos
    from eval_pi05_kit import require_idle_gpu

    require_idle_gpu()
    manifest = []
    for stage in STAGES:
        chosen = select_videos(payload["results"], stage)
        lookup = {r["episode"]: r for r in chosen}
        rendered = render_videos(out / f"{stage}_k50", {"results": chosen}, 3)
        assert len(rendered) == 3
        for video in rendered:
            rec = lookup[video["episode"]]
            path = Path(video["file"])
            kind = "placed" if rec["placed"] else "failed"
            seed = f"_seed{rec['seed_index']}" if rec["control"] == "model" else ""
            filename = f"{stage}_{rec['control']}_demo{rec['source_episode']:02d}{seed}_{kind}.mp4"
            manifest.append(dict(video, stage=stage, control=rec["control"],
                                 filename=filename, source_episode=rec["source_episode"],
                                 source_frame=rec["source_frame"], seed_index=rec["seed_index"],
                                 failure_category=rec["failure_category"],
                                 sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    write_json(out / "videos_manifest.json", manifest)


def summary(out, payload, stages, conclusion=None):
    rows = payload["results"]
    lines = ["# 方案 06 近距离接手测试", ""]
    if conclusion:
        lines.extend((conclusion, ""))
    lines.extend((
        f"共安排 {payload['total']} 局，完成 {payload['completed']} 局，"
        f"起点不稳 {payload['bad_start']} 局，程序报错 {payload['error_count']} 局。",
        "", "表格里的分母是起点通过检查的局数。盒子在起步时已经够到或夹起的，也计入对应列。"
        "放好沿用旧评测判定，即结束时盒子已松开、中心在红框内且没有明显倾斜。", "",
        "| 阶段 | 模型 K=50 够到 / 夹起 / 放好 | 真人动作 放好 | 保持指令 放好 | 模型 K=10 够到 / 夹起 / 放好 |",
        "|---|---|---|---|---|",
    ))
    metrics = ("reached", "picked", "placed")
    for stage in stages:
        group = [r for r in rows if r["stage"] == stage]
        model = [r for r in group if r["control"] == "model" and r["exec_steps"] == 50]
        human = [r for r in group if r["control"] == "human"]
        hold = [r for r in group if r["control"] == "hold"]
        k10 = [r for r in group if r["control"] == "model" and r["exec_steps"] == 10]
        lines.append(f"| {stage} {STAGE_LABELS[stage]} | {count(model, metrics)} | {count(human, ('placed',))} | "
                     f"{count(hold, ('placed',))} | {count(k10, metrics) if k10 else '—'} |")
    lines.extend(("", "## 模型失败分类", "",
                  "“合爪”按模型首次发出低于 20% 开度的指令判定。"
                  "“合爪前已移开”按够到后、发出合爪指令前曾离盒子 5 厘米或更远判定。", ""))
    for stage in stages:
        for k in (50, 10):
            group = [r for r in rows if r["stage"] == stage and r["control"] == "model"
                     and r["exec_steps"] == k and r["status"] == "ok"]
            if not group:
                continue
            failures = Counter(r["failure_category"] for r in group if not r["placed"])
            text = "，".join(f"{FAIL_LABELS[reason]} {n} 局" for reason, n in failures.most_common()) or "无失败"
            lines.append(f"- {stage} K={k}，{text}。")
    lines.extend(("", "## 接手时已完成的动作与补充判定", "",
                  "| 阶段 | K | 接手时已够到 / 已夹起 | 接手后才夹起 | 在框内松手 / 结束仍夹着 / 够到前开过一半 |",
                  "|---|---|---|---|---|"))
    for stage in stages:
        for k in (50, 10):
            group = [r for r in rows if r["stage"] == stage and r["control"] == "model" and r["exec_steps"] == k]
            if not group:
                continue
            valid = [r for r in group if r["status"] == "ok"]
            new_picks = sum(r["picked"] and not r["picked_at_start"] for r in valid)
            extras = ("released_at_goal", "still_holding_end", "opened_before_reach")
            lines.append(f"| {stage} | {k} | {count(group, ('reached_at_start', 'picked_at_start'))} | "
                         f"{new_picks}/{len(valid)} | {count(group, extras)} |")
    lines.extend(("", "## 起点不稳的局", "",
                  "同一示范和接手帧会用于多种对照。下面每行合并这些局，逐局记录仍可在 JSON 中查询。",
                  "", "| 阶段 | 示范与接手帧 | 最大移动 | 原因 | 排除局数 |", "|---|---|---|---|---|"))
    rejected = {}
    for r in rows:
        if r["status"] == "bad_start":
            rejected.setdefault((r["stage"], r["source_episode"]), []).append(r)
    for (stage, ep), group in sorted(rejected.items()):
        head = group[0]
        reason = "、".join(BAD_LABELS[v] for v in head["bad_start_reasons"])
        lines.append(f"| {stage} | ep{ep:02d} 第 {head['source_frame']} 帧 | "
                     f"{head['settle']['max_box_drift_mm']:.2f} mm | {reason} | {len(group)} |")
    if not rejected:
        lines.append("| — | — | — | — | 0 |")

    manifest = out / "videos_manifest.json"
    if manifest.exists():
        lines.extend(("", "## 录像", ""))
        for rec in read_json(manifest):
            lines.append(f"- [{rec['filename']}]({rec['filename']})，示范 {rec['source_episode']:02d}"
                         f" 从第 {rec['source_frame']} 帧接手。")
    lines.extend(("", "## 自检和统计口径", "",
                  "- 回放的 qpos[t] 是执行动作 t 之后的姿态。接手时按方案将动作 t 保持 10 帧，"
                  "真人对照按方案从动作 t 开始继续。真人动作到录制末尾时结束，所有局最多 600 帧。",
                  "- 旧版保存的同一局动作重放 1,500 帧，姿态逐位相同，见 legacy_fixed_action.json。"
                  "100 帧回放在更新后的阈值内通过，见 replay_selfcheck_authorized.json。",
                  "- 够到指夹爪中心离盒子不到 5 厘米。夹起指两侧手指都碰到盒子，"
                  "同时盒子底面离桌面超过 3 厘米。",
                  "- 框内松手指曾夹住盒子，失去双侧接触后两侧手指都离开时，盒子中心仍在红框内，"
                  "且盒底在桌面附近或以上。够到前张开按仿真夹爪实际开度判断。",
                  "- K=50 是每走 50 步重新看画面，K=10 是每走 10 步重新看画面。"
                  "两个设置对同一示范和重复编号使用相同的随机数种子。",
                  "- 逐局记录保存在 results.json 的 results 字段。",
                  ""))
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("intermediate", "merge", "videos", "summary"))
    parser.add_argument("--out", type=Path, default=ROOT / "runs/handoff_06")
    parser.add_argument("--conclusion")
    args = parser.parse_args()
    out = args.out.resolve()
    safe_runtime(out)
    os.chdir(out)
    if args.operation == "intermediate":
        stages = ("S2", "S1")
        payload = collect(out, stages, False)
        write_json(out / "intermediate.json", payload)
        (out / "intermediate.md").write_text(summary(out, payload, stages))
        print("\n".join(summary(out, payload, stages).splitlines()[:10]), flush=True)
    elif args.operation == "merge":
        payload = collect(out, STAGES, True)
        write_json(out / "results.json", payload)
        print({k: payload[k] for k in ("total", "completed", "bad_start", "error_count")}, flush=True)
    elif args.operation == "videos":
        render_all(out, read_json(out / "results.json"))
    else:
        (out / "summary.md").write_text(summary(out, read_json(out / "results.json"),
                                                STAGES, args.conclusion))


if __name__ == "__main__":
    main()
