# OCM 同相机相对位姿与 C5 余量复核

2026-12-08 · MuJoCo 3.17.0 · 带虚拟标记的 PiPER X CRM 夹具。

单独为托盘和槽口挑选视图时，跨相机外参误差会进入相对位姿。同相机策略要求同一视图同时得到两组有效位姿，再按两个拟合残差之和选取相机。相同的刚体相机外参在 `inv(T_B_S) @ T_B_O` 中抵消。控制需要将位移映射回基座坐标，基座方向误差仍需独立验证。原有视图冲突、观测质量、接触与关节约束在两组共用。普通 OCM 运行使用原默认策略，候选仅供明确选用的离线对照。

## RGB-D 回放

使用上次的 10 组双相机捕获和 19 档扰动，两种策略分别执行 190 次估计。独立选视的 190 条输出逐项复现。此步骤回放像素并评分，无控制指令。

| 输入 | 独立选视 | 同相机配对 |
|---|---:|---:|
| 无扰动，最大相对 XY 误差 | 0.366 mm（10/10） | 0.038 mm（10/10） |
| 顶视沿世界 X 偏移 0.5 mm，最大相对 XY 误差 | 0.494 mm（10/10） | 0.038 mm（10/10） |
| 上述偏移下超过 0.4 mm 的接纳帧 | 3/10 | 0/10 |
| 侧视一个托盘标记被遮挡，估计接纳 | 10/10 | 0/10 |
| 顶视外参偏移 2.5 mm，估计接纳 | 0/10 | 0/10 |

仅侧视带深度时两组都接纳 10/10，仅顶视带深度时两组都接纳 0/10。缺少同框观测返回 `NO_COMMON_VIEW`。大偏移由既有双视图冲突门禁拒绝。覆盖率计数使用全部输入，误差只使用已接纳的观测。 [归档实验与数据](../evidence/20261208_ocm_same_view/summary.json)

## B3 配对闭环

4 个工况 × 4 档故障 × 2 种策略，共 32 次物理仿真。每对使用相同初始状态、模型、控制窗口和提交。所有后续动作由仿真位置伺服执行。顶视扰动作用于观察器所用的外参，模型渲染相机位置保持固定。

| 工况组合（每列 4 次） | 独立选视末端误差中位数 | 同相机配对末端误差中位数 | 两组 C4 Level D |
|---|---:|---:|---:|
| 无扰动 | 2.061 mm | 2.072 mm | 各 0/4 |
| 顶视沿世界 X 偏移 0.5 mm | 2.315 mm | 2.072 mm | 各 0/4 |
| 顶视外参绕世界 Z 旋转 0.25° | 2.248 mm | 2.072 mm | 各 0/4 |
| 侧视缺失 | 5.277 mm | 5.277 mm | 各 0/4 |

同相机臂在前 3 档均选同一个侧视相机，逐工况闭环终点一致。无扰动时两组表现相近。偏移时 `held_yaw_smooth` 从独立选视的 1.301 mm 减至 0.805 mm，低摩擦时同相机仍为 7.534 mm。仅顶视可用时，两策略各 4 次都没有有效末帧，也没有修正指令。原生名义 B3 与原生 C5 B5 的输出复现了已合并基线，比较排除了墙钟耗时。该小样本作为局部模型诊断，估计误差与最终物理误差在表中分别记录。

## C5 余量

主批次完成后增加已知能过 C4 Level D 的 `center_step` 诊断，独立选视与同相机各试无扰动和 0.5 mm 顶视外参偏移，共 4 次。这 4 次均到 **0.091 mm** 的 C4 水平误差。最终托盘倾斜 **2.10°**，在槽坐标 X 轴的名义投影余量为 **−1.167 mm**，尚未扣除观测误差。仿真真值给出的同轴余量为 **−1.159 mm**。同相机情况下，观测预留为 **0.743 mm**，去除交叉相机平移预留后，两轴余量为 **−1.910 / −0.292 mm**。4 次全部停在 `NO_POSITIVE_ALIGNMENT_MARGIN`，发出 0 条入槽指令。 [投影与真值评分](../evidence/20261208_ocm_same_view/summary.json)

0.5 mm 差分外参预留是针对混合相机估计的实验假设。现行观察器为两个物体各保留至少 0.35 mm 的预算，名义水平居中的夹具每侧只有 0.5 mm。即使先修正姿态，入槽还需要以独立数据建立更合适的误差边界。同相机提高偏置鲁棒性，接触策略和入槽权限仍沿用原前置条件。

## 复现

使用 MuJoCo 3.17.0、NumPy 2.5.5、EGL 及冻结任务中的许可 rjx 模型资产。首先按 [原视觉扰动报告](https://github.com/JCHENG-Robotics/jcheng-research/blob/f6091b8b203142f005769716f2cafab25f919005/experiments/20261208-ocm-generation-1/vision-robustness.md) 生成原始 RGB-D 捕获。`REPLAY_SCRIPT` 指向该报告的原分析脚本，`REPLAY_JSON` 指向对应原始评分，`CAPTURE_ROOT` 指向捕获目录。用新目录保存输出。

```sh
export MUJOCO_GL=egl
python scripts/ocm_same_view_replay.py \
  --previous-analysis "$REPLAY_SCRIPT" --previous-results "$REPLAY_JSON" \
  --capture-root "$CAPTURE_ROOT" --out /tmp/ocm-same-view-replay.json
for fault in clean top_shift top_yaw side_unavailable; do
  python scripts/ocm_same_view.py --fault "$fault" --out "/tmp/ocm-same-view-$fault"
done
for fault in clean top_shift; do
  python scripts/ocm_same_view.py --fault "$fault" --case center_step \
    --out "/tmp/ocm-same-view-c5-$fault"
done
```

主批次来源 `d301ed4`，单案例 C5 诊断来源 `be3623b`。全部摘要含运行清单摘要、每次产物的 SHA-256 和回放输入指纹。 [数据](../evidence/20261208_ocm_same_view/summary.json) · [既有 OCM 协议](OCM-G1-PROTOCOL.md)
