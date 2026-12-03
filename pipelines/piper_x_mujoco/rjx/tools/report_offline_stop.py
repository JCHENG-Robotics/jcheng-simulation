"""Write a truthful Plan-03 report when step 1 fails. Never run simulation."""
import csv
import json
from pathlib import Path
import subprocess
from pi05_offline_check import DEFAULT_OUT, ROOT, safe_runtime, dump

out=DEFAULT_OUT
safe_runtime(out)
def read(name):
    return json.loads((out/name).read_text())

r=read('offline_results.json')
assert not r['gate']['passed'], 'This report is only for the mandatory step-1 stop.'
load=read('offline_load.json');diag=read('offline_diagnostics.json')
before=read('audit_before.json');after=read('audit_after.json')
timing=read('offline_timing.json')
tracked=subprocess.check_output(['git','-C',str(ROOT),'diff','--name-only',before['head'],'HEAD'],text=True).splitlines()
expected={'tools/eval_audit.py','tools/pi05_offline_check.py','tools/pi05_offline_diagnose.py','tools/report_offline_stop.py'}
assert set(tracked)==expected,tracked
assert subprocess.check_output(['git','-C',str(ROOT),'diff','HEAD','--name-only'],text=True)==''
assert subprocess.check_output(['git','-C',str(ROOT),'diff','--cached','--name-only'],text=True)==''
changed_count=sum(len(v['added'])+len(v['removed'])+len(v['changed']) for v in after['comparison'].values())
primary=diag['primary_gripper_events']
audit_status='达成' if changed_count==0 else '写入范围与提交检查达成；受保护目录审计有变化，不能判定来源'
criteria=[
    dict(number=1,status='没达成',reason='离线核对完成，关节部分通过，夹爪开合时机不通过；相对动作和两个对照组都有证据。'),
    dict(number=2,status='没达成（未开展）',reason='第1步停止条件已触发，没有进入相机对齐，也没有改 main_cam.xml。'),
    dict(number=3,status='没达成（未开展）',reason='未比较仿真图与真机图，仿真可信程度尚不确定。'),
    dict(number=4,status='没达成（未开展）',reason='真实开局 0/96 局，随机开局 0/100 局；没有启动仿真。'),
    dict(number=5,status='部分达成',reason='本次离线数字来自 offline_results.json，可用原始预测重算；results.json 明确标注停止状态。闭环统计尚不存在。'),
    dict(number=6,status='没达成（未开展）',reason='没有闭环录像和新 qpos 回放，未测试 view_replay.py。'),
    dict(number=7,status=audit_status,reason=f'已跟踪文件仅新增4个工具脚本并已提交；所有场景零改动。受保护目录变化条目数 {changed_count}，逐项见审计。'),
]
result=dict(status='stopped_after_step1_offline_failure',stop_reason='gripper_timing_failed',
    checkpoint='/home/ums-5090/rjx/pi0.5_checkpoint/003000/pretrained_model',offline=r,
    closed_loop=dict(status='not_started',real_completed=0,real_required=96,random_completed=0,random_required=100,
        results=None,success_rate=None,reason='Mandatory step-1 gate failed; no simulation launched.'),
    acceptance=criteria,commits=dict(start=before['head'],finish=after['head']),
    changed_tracked_files=tracked,protected_audit_change_count=changed_count)
dump(out,'results.json',result)
with (out/'offline_failure_table.csv').open('w',newline='') as f:
    writer=csv.writer(f)
    writer.writerow(['示范','取样帧','阶段','夹爪开合一致率','真机开始开度百分比','真机结束开度百分比','模型种子0开始开度百分比','模型种子0结束开度百分比','说明'])
    for row in diag['per_sample_gripper']:
        real=row['actual_gripper_start_end'];model=row['predicted_gripper_start_end_by_seed'][0]
        writer.writerow([f"ep{row['episode']:02d}",row['frame'],row['phase'],f"{row['agreement']:.6f}",*real,*model,
            '该取样有开合不一致；详见动作曲线' if row['agreement']<1 else '该取样的开合类别一致'])

lines=[
    '# 新权重 003000：离线核对未通过，按方案停在第 1 步',
    '',
    '**这份权重的仿真成功率目前不确定：还没进入仿真。主要已发现的问题是夹爪开合时机不可靠，仿真画面的可信程度也尚未评测。**',
    '',
    f"已完成 5 条示范 × 6 个时刻 × 3 个随机种子 × 3 组输入，共 270 个动作块预测。每个动作块是未来 50 步，约 1.67 秒；没有启动物理仿真。",
    '',
    '## 第 1 步的结果',
    '',
    f"权重共有 {load['parameter_count']:,} 个参数。文件和程序的参数键各 {load['checkpoint_keys']} 个，缺失 {load['missing_count']} 个、多余 {load['unexpected_count']} 个；视觉参数名已经匹配，不需要修补。按配置使用 bfloat16；程序本身让部分视觉和归一化计算保留 float32，这一行为没有改动。",
    '',
    '权重里虽然有“相对动作处理”这道工序，但前处理的 enabled、后处理的 enabled 和模型 use_relative_actions 三处全部为 false，也就是都关着。**模型输出直接是目标姿态；后处理只把缩放过的数字换回百分比，不再加当前状态。** 当前状态仍会随任务文字一起输入模型。若以后权重启用了相对动作，脚本会把后处理和前处理缓存的原始状态连起来，再做加回当前状态的操作。',
    '',
    f"动作先缩放、再还原的最大误差只有 {diag['normalization_roundtrip_all_30x50x14_max_error_pct']:.8f} 个百分点。两份保存的动作缩放统计量一致；三路图像的改名和数值保持检查均通过。未发现这些环节的配置错配，但仍不能保证排除了所有潜在兼容问题。",
    '',
    '这里的“误差 1 个百分点”，指关节行程刻度差 1 格，不是成功率。不同关节每格对应的角度不同；夹爪每格约 0.995 毫米。物理右臂对应数据 left 的前 7 维，不能按名字把另一只不动的手算进去。',
    '',
    '| 输入组 | 右臂前10步平均误差（百分点） | 右臂50步平均误差（百分点） | 夹爪50步误差（毫米） |',
    '|---|---:|---:|---:|',
]
for key,label in [('real','真机图 + 正确状态'),('black','全黑图 + 正确状态'),('swapped_state','真机图 + 别的时刻状态')]:
    g=r['groups'][key]
    lines.append(f"| {label} | {g['right_arm_mae_first10_pct']:.3f} | {g['right_arm_mae_50_pct']:.3f} | {g['right_gripper_mae_mm']:.2f} |")
lines += [
    '',
    f"固定姿态参照：用全部 45,363 帧动作的各维中位数，得到一个始终不变的姿态。它的前10步误差是 {r['baseline']['fixed_first10_right_arm_mae_pct']:.3f} 个百分点；模型是 {r['groups']['real']['right_arm_mae_first10_pct']:.3f}，小了 {r['baseline']['improvement_fraction']:.1%}，关节部分通过。补充参照：如果始终保持当前姿态，前10步误差只有 {r['baseline']['current_state_first10_right_arm_mae_pct']:.3f}；这说明短时间内真人动作本来变化就小，不能只凭模型胜过固定姿态就说它很好。",
    '',
    f"**夹爪部分不通过。** 全部未来步的“开 / 合”一致率 {r['gripper']['agreement']:.1%}；真机要合时模型也给合的比例 {r['gripper']['close_recall']:.1%}；真机要开时模型也给开的比例只有 {r['gripper']['open_recall']:.1%}。沿用现有回放的阈值：开度 <20 记为合，否则记为开。",
    '',
    f"重点看五次主夹取、五次主松手，各跑三个种子，共 {primary['total']} 个时机：只有 {primary['matched']} 个在前后10帧（约0.33秒）内给出同方向开合，即 {primary['rate']:.1%}。如果把松手后出现的另外两次重新合拢也计入，则为 9/36=25.0%。这两种算法都显示时机不可靠。",
    '',
    '具体例子：ep03 松手前取样，真人在未来第15步开始打开，模型种子0在整个50步内都没达到“打开”阈值；ep33 松手前同样如此。ep12 接近夹取时，真人在未来第25步合拢，种子0却在第8步就合了，早17帧，约0.57秒。图中的黑色线是夹爪，实线是真人、虚线是种子0，淡色带覆盖三个种子的输出范围。',
    '',
    '通过门槛在第一次推理前已写入 offline_gate_definition.json：关节误差至少比固定姿态小20%，且按示范分组统计的改善区间下限大于0；开合一致率、该合时合与该开时开均至少90%，开合事件至少80%在前后10帧内匹配。这是把方案里的文字要求量化，原方案没有给这些具体数值。此次夹爪差距很大，结论不取决于门槛附近的小差异。',
    '',
    '## 对照组和随机波动',
    '',
    f"只换噪声种子、仍用同一真机图和状态，右臂动作之间平均差 {r['sensitivity']['real_seed_pair_right_arm_difference_pct']:.3f} 个百分点，夹爪差 {r['sensitivity']['real_seed_pair_right_gripper_difference_pct']:.3f} 个百分点（约 {r['sensitivity']['real_seed_pair_right_gripper_difference_pct']*.995:.2f} 毫米）。夹爪输出随种子明显波动，不能称为稳定。",
    '',
    f"使用相同随机噪声时，全黑图相对真机图的右臂动作差 {r['sensitivity']['black_vs_real_right_arm_difference_pct']:.3f} 个百分点；换状态相对正确状态的右臂动作差 {r['sensitivity']['swapped_state_vs_real_right_arm_difference_pct']:.3f} 个百分点。两组误差都明显变大，说明此次输入变化确实影响了输出，有模型在利用图像和状态的证据；这不等于证明它正确理解了任务。",
    '',
    '右臂每个关节的50步平均绝对误差如下（平均绝对误差就是把每次差多少取正数后求平均）：',
    '',
    '| 关节 | 误差（百分点） | 换成角度 |',
    '|---|---:|---:|',
]
for j in range(6):
    g=r['groups']['real'];lines.append(f"| 右臂关节{j+1} | {g['mae_pct_per_dim'][j]:.3f} | {g['right_joint_mae_deg'][j]:.3f}° |")
lines += [
    '',
    f"推理用物理 GPU 1；开始前检查无训练进程，未操作其他进程。90批推理合计 {sum(t['elapsed_s'] for t in timing):.2f} 秒，每批3个动作块，中位耗时 {sorted(t['elapsed_s'] for t in timing)[len(timing)//2]:.3f} 秒。最高实际分配显存 {max(t['peak_allocated_mib'] for t in timing):.0f} MiB，最高预留显存 {max(t['peak_reserved_mib'] for t in timing):.0f} MiB。这个速度是离线推理速度，还没有“仿真每局耗时”。结束后推理进程已正常退出。",
    '',
    '## 后续步骤与验收逐条对照',
    '',
    '第2步相机对齐、第3步真机图与仿真图比较、第4步闭环评测均未开展。没有生成像素点确认图，也没有改相机。第5步仅整理了本次离线停止报告，不能算全部评测流程完成。原先真人动作回放放好36/48是既有参照，不是这次权重的成绩。',
    '',
    '| 第5节验收项 | 是否达成 | 说明 |',
    '|---|---|---|',
]
for c in criteria:
    lines.append(f"| {c['number']} | {c['status']} | {c['reason']} |")
lines += ['', '## 审计与提交', '', f"开始提交：`{before['head']}`；本次脚本提交：`{after['head']}`。新增文件只有四个 tools 脚本，未改任何已有场景、环境类、参考脚本或共享环境，也未执行场景生成脚本。", '']
for base,diff in after['comparison'].items():
    lines.append(f"- `{base}`：新增 {len(diff['added'])}，移除 {len(diff['removed'])}，修改时间/大小/权限变化 {len(diff['changed'])}。")
    for path in diff['added']+diff['removed']+list(diff['changed']):
        lines.append(f'  - `{path}`')
lines += [
    '',
    '审计保存完整的开始/结束修改时间清单、文件大小和权限，以及各目录最新40条。读取导致的访问时间变化不作为写入判断。若上面存在变化，只记录路径，不判断是谁修改的。',
    '',
    '## 产出位置与复核方法',
    '',
    '- 5090：`/home/ums-5090/wyt/piper_kit/runs/eval_003000/`。',
    '- 本机：`/home/wyt/桌面/YQ_robot/outputs/eval_003000/`。',
    '- 主要报告：`summary.md`；30格动作对比图：`offline_check.png`；输入预览：`offline_input_contact_sheet.jpg`。',
    '- 数字：`results.json`、`offline_results.json`；开合明细：`offline_failure_table.csv`；加载/处理诊断和审计：同目录中的 json 和日志。',
    '- 原始输入与预测只留5090：`offline_inputs.npz`、`offline_predictions.npz`，未拷回本机。没有闭环录像或新 qpos 文件。',
    '- 在5090仓库内只用指定解释器执行 `tools/pi05_offline_check.py analyze`，可以从原始预测重算数字和图片；这一步只用CPU。',
    '',
    '## 不确定与方案外发现',
    '',
    '失败究竟主要来自训练尚不充分，还是其他尚未发现的兼容差别，目前不确定。已核对的相对动作开关、改名、缩放与单位没有发现问题；不能据此断言所有前后处理都绝对正确。没有进行额外训练、改阈值放行、换任务文字或试跑仿真。',
    '',
    '方案背景“有相对动作工序”容易被误读为“已启用相对动作”，实际保存的三个开关都为 false；这已按权重文件纠正理解，未修改权重。环境缺少 matplotlib，图用已有 PIL 绘制，未装包。CPU诊断辅助脚本第一次漏导入 PI05 专属处理注册模块，报错后只在新脚本中补充导入，复查通过；原始错误保留在 offline_diagnose_first_attempt.log。正式270次动作块预测没有报错。',
    '',
    '提交时仓库没有配置作者身份，首次提交未成功。之后仅在本次 git 命令中指定 Codex 身份完成提交，未修改全局或仓库的身份设置；最终审计与报告是在成功提交后重新生成的。',
    '',
    '盒子实测尺寸与仿真尺寸差异、已有侧翻问题和腕部相机差别是方案列出的后续关注项；本次未重新验证，也未修复。',
    '',
    '**一句话结论：这份权重在真机记录上已暴露出夹爪开合时机不可靠；仿真水平和仿真成绩可信程度都还不确定，因此按方案停在第1步。**',
]
(out/'summary.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(dict(status=result['status'],gate=r['gate'],commit=after['head'],protected_changes=changed_count,report=str(out/'summary.md')),ensure_ascii=False))
