# OCM C5 同相机 RGB-D 误差界扰动复核

2026-12-08 · PiPER X CRM · MuJoCo 3.17.0 / EGL

编译模型的名义单侧余隙为 0.50 mm，原观测预算大于这项余隙。本轮冻结真实仿真渲染，检验此前在悬空调平阶段得到的模型经验界 X 0.05860 mm、Y 0.08256 mm 是否覆盖带传感偏差的进场观测。经验界沿用既有记录。 [槽口几何预算](OCM-C5-GEOMETRY-BUDGET.md) · [原调平误差界](OCM-LEVELING-VALIDATION.md)

## 冻结与复放

原控制器完成五个无接触进场试次。已有工况为 `center_step`、`y_pos`、`held_view_xy`。新工况 `held_sensor_xy` 使用托盘初始 X +0.35 mm、Y −0.35 mm、偏航 −0.25°。`held_sensor_friction` 使用 X −0.35 mm、Y +0.35 mm、偏航 +0.25°，摩擦系数为 0.28。

每个试次在 80、60、40 和 30 mm 四站额外采集原侧视与备用东南高位的注册 RGB-D，共 40 组。各相机独立解算托盘与槽，直接在同一相机坐标下构造相对位姿。用碰撞盒角点计算四侧余量并取各轴最小值，以仿真真值评分。无扰动复放与原控制器的同相机位姿逐帧核对。每个扰动只修改冻结帧中的指定字段。原物理路径和 C5 预检来自冻结采集过程。 [输入哈希与评分定义](../evidence/20261208_ocm_c5_sensor_budget/summary.json)

## 误差界的覆盖

表中每个条件均复放 40 组帧。超界统计仅计入通过原观测质量检查的帧。经验界比较针对 X、Y 两轴各自最小余量的有符号高估。

| 输入条件 | 有效帧 | 超出先前经验界的帧 |
|---|---:|---:|
| 无扰动 | 40 | 0 |
| 深度尺度 −0.2% / +0.2% | 40 / 40 | 0 / 0 |
| 深度尺度 −0.5% / +0.5% | 0 / 0 | — |
| 深度零偏 −1 mm / +1 mm | 40 / 40 | 0 / 5 |
| 深度相对 RGB 左移 / 右移 1 像素 | 38 / 40 | 0 / 8 |
| RGB 全遮挡 | 0 | — |

+1 mm 零偏下，X 轴余量最大高估 **0.08404 mm**。深度右移 1 像素时，X 轴最大高估 **0.06988 mm**。每项测试沿用同一个冻结误差界，全部 40 组原始帧均保留。这些超界均发生在 80 mm 站。合并统计两个新工况，+1 mm 零偏和 1 像素右移分别出现 2 帧和 3 帧超界。30 mm 站的有效帧在本批承受的这些扰动下保持在经验界内，复放结果覆盖的是同模型、同标记条件下的有限样本。 [逐扰动、站位及留出统计](../evidence/20261208_ocm_c5_sensor_budget/summary.json)

两种 ±0.5% 深度尺度变化均因原不确定度上限被拒，全遮挡均缺少标记拟合。400 次复放中有 278 次给出可用位姿。按原观测预算计算，278 次的双轴余量均未同时为正。五条冻结物理路径的最低空气间隙为 **30.725 mm**，C5 原预检全程拒绝，入槽指令为 **0**。此次覆盖了固定偏差和单方向配准扰动。实际传感器的尺度稳定性、注册精度、目标材料及接触阶段仍需独立验证。

## 复现

使用许可 rjx 网格、MuJoCo 3.17.0 和 EGL。采集档案保留原始 RGB、光轴深度、取样时刻、仿真真值和各文件哈希。分析器验证源文件记录和每帧校验和。五个试次均须以 `STATIONS_COMPLETE` 结束，且四站各有两台相机的唯一帧。早停、缺帧或重复站点与相机组合会中止评分。

```sh
export MUJOCO_GL=egl
mkdir -p "$RUNS"
for case in center_step y_pos held_view_xy held_sensor_xy held_sensor_friction; do
  python scripts/ocm_c5_sensor_capture.py --case "$case" --out "$RUNS/$case"
done
python scripts/ocm_c5_sensor_budget.py --runs "$RUNS" --out "$RUNS/summary.json" \
  --frames-out "$RUNS/per-frame.json"
bash scripts/check_repo_gate.sh
```
