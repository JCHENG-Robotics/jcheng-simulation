# OCM 托盘调平与 C5 余量验证

2026-12-08 · MuJoCo 3.17.0 · PiPER X CRM 带标记仿真。

上一轮同相机试验的名义工况以 0.091 mm 通过 C4 Level D。托盘倾斜 2.10°，槽口 X 轴的名义投影余量为 −1.167 mm。此次在相同的 C4 末端状态后，增加一段悬空调平试验和单独的观测误差复核。 [同相机基线](OCM-SAME-VIEW-VALIDATION.md)

## 成对试验

五次有符号探针比较零指令与槽坐标 X/Y 轴上各 ±0.55° 的法兰旋转请求，窗口均为 0.55 s。介入姿态由同相机 RGB-D 估计闭环控制，仿真真值单独用于评分。七组工况各运行停留和调平两个臂，共 14 次。调平以托盘观测位置为旋转支点，小幅补偿 XY，并以 0.25° 与 0.25 mm 为控制目标。最多 6 个 0.55 s 窗口。每个指令受 0.55°、2.5 mm 法兰平移和 0.04 rad 关节增量约束。每个窗口开始时以观测检查托盘最低点在槽坐标系中高于 40 mm，夹持双侧接触与夹具/地面接触守卫沿用 C4。

X 与 Y 轴的托盘有符号响应分别约为 **0.228、0.616°/请求度**。Y 轴正、负探针所实现的法兰增量分别为 +0.360°、−0.315°，托盘变化为 +0.373°、−0.304°。零指令的托盘 Y 轴角度亦变化 +0.071°，因此使用成对差分估计响应。X 轴探针的法兰绕槽 Z 轴同时有约 ±0.20° 的旋转分量，结果只描述这组姿态和指令的局部耦合。 [探针数据](../evidence/20261208_ocm_leveling/summary.json)

首轮调平在七组中均比同窗停止对照的最终倾斜更小。名义和 `y_pos` 的后续联合命令被原限位拒绝。用 1、0.5、0.25 三个比例尝试通过原运动学与增量检查，按最先可行的比例执行一次。两组用于复现已知拒绝，另以三个未用于此缩步设计的工况复核。共补充 8 次运行。

| 工况 | 固定步长末端倾斜 | 缩步末端倾斜 | 缩步末端 XY | 缩步终止 |
|---|---:|---:|---:|---|
| 名义 `center_step` | 1.724° | 0.144° | 0.191 mm | 窗口完成 |
| `y_pos` | 1.485° | 0.159° | 0.201 mm | 窗口完成 |
| 新工况 `x_neg_step` | 1.685° | 0.187° | 0.247 mm | 窗口完成 |
| 新工况 `x_pos_smooth` | 0.152° | 0.152° | 0.259 mm | 窗口完成 |
| 新工况 `held_friction_yaw` | 0.278° | 0.278° | 0.053 mm | 窗口完成 |

名义工况从 **2.097° 降到 0.144°**，XY 终点 **0.191 mm**。两次原请求拒绝后的物理修正使用 0.5 倍请求。新工况中一组获得改善，另两组使用完整步长并复现固定步长终点。C5 仍要求初始 C4 和调平后都满足 Level D。 [成对终点与各步比例](../evidence/20261208_ocm_leveling/summary.json)

## C5 余量和观测误差

名义调平后的双轴投影余量为 **+0.301/+0.479 mm**，仿真真值评分为 **+0.308/+0.467 mm**。原观察器留出 0.749 mm，现行 C5 门禁得到 **−0.449/−0.270 mm**，原因仍为 `NO_POSITIVE_ALIGNMENT_MARGIN`。`y_pos` 也恢复名义正余量且被相同门禁拒绝。27 次试验的入槽命令均为 0。

在 3 个校准场景的 32 次观测，按槽 X/Y 分别取名义余量高估最大值，再加预设的 0.050 mm，得到 **0.059/0.083 mm** 的模型内经验边界。4 个留出场景的 56 次观测最大高估为 **0.012/0.039 mm**，超界为 0/56。名义缩步终点用此预算单独重算的下界为 **+0.242/+0.397 mm**。帧间相关，且数据来自理想标记、单一夹具模型、相同相机和同一光学条件。该经验边界用于复核误差来源，现行安全预算和接触策略依旧执行。 [余量与校准留出明细](../evidence/20261208_ocm_leveling/summary.json)

## 复现

使用许可 rjx 网格资产与 EGL。替换 `RUNS` 为新的输出目录。主要 19 次运行来源 `b0eb1f9`，缩步 8 次来源 `13ee8ca`。分析器检查仿真范围、源标签、产物校验和及各对初态。

```sh
export MUJOCO_GL=egl
for probe in zero x_plus x_minus y_plus y_minus; do
  python scripts/ocm_leveling.py --case center_step --policy "$probe" --out "$RUNS/probe-$probe"
done
for scenario in center_step center_smooth y_pos held_xy_yaw held_yaw_smooth x_pos_step low_friction; do
  python scripts/ocm_leveling.py --case "$scenario" --out "$RUNS/paired-$scenario"
done
for scenario in center_step y_pos; do
  python scripts/ocm_leveling.py --case "$scenario" --policy backoff --out "$RUNS/refinement-$scenario-backoff"
done
for scenario in x_neg_step x_pos_smooth held_friction_yaw; do
  for policy in level backoff; do
    python scripts/ocm_leveling.py --case "$scenario" --policy "$policy" --out "$RUNS/refinement-$scenario-$policy"
  done
done
python scripts/ocm_leveling_analysis.py --runs "$RUNS" --include-backoff --out "$RUNS/summary.json"
```

同相机变更合并后，在 Simulation main `92ed0df` 上复核上一专项。36 条仿真记录排除墙钟时间后逐项一致，380 条 RGB-D 回放结果一致。在同一主线基底检出本次调平改动后，名义缩步试次也逐项复现。主线基底加调平改动的本地门禁为 172 项通过、3 项跳过。 [同相机合并后回归](../evidence/20261208_ocm_leveling/same-view-main-regression.json)
