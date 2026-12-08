# OCM 无接触进场的 RGB-D 备用视角验证

2026-12-08 · PiPER X CRM · MuJoCo 3.17.0 / EGL

上一轮在 80、60、40、30 mm 四个悬空站位获得有效同相机位姿，但原顶视单独无法提供有效观测。此次在相同仿真状态上旁路采集第二路 RGB-D，全程由上一轮的相机组合和控制器执行原路径。C5 使用现有观测预算和预检。 [无接触进场基线](OCM-PREINSERT-APPROACH-VALIDATION.md)

## 机位筛选

名义 `center_step` 的初筛覆盖四个候选，最佳只覆盖 2/4 站。随后仍在同一个开发工况加入六个邻近机位。十个机位中四个覆盖 4/4 站。按站位覆盖率排序，再按槽到托盘相对位置最大误差排序，选定东南高位 `south_east_high`。其仿真安装位置为 (0.440, −0.560, 0.530) m，观察目标为 (0.225, 0, 0.071) m。与原侧视安装点相距 0.201 m，对目标的视线夹角为 13.3°，视场角同为 41°。选定后固定机位，在 `y_pos` 与新的 `held_view_xy` 上确认，新场景的初始托盘偏置为 X +0.5 mm、Y −0.5 mm、偏航 +0.35°。 [候选、源文件和试次哈希](../evidence/20261208_ocm_dual_view/summary.json)

## 站位覆盖与精度

三组工况各到达四个站位。两个原有工况与冻结批次的四站真值、最低间隙和末端预检逐项一致。新增工况最低空气间隙为 30.738 mm，原有两组为 30.727 和 30.725 mm。可用的每条观测均从同一相机同时解算托盘和槽。

| 观测通道 | 有效站位 | 最大相对位置误差 | 最大相对角度误差 |
|---|---:|---:|---:|
| 原侧视单独 | 12 / 12 | 0.03655 mm | 0.01213° |
| 原顶视单独 | 0 / 12 | — | — |
| 东南高位单独 | 12 / 12 | 0.03094 mm | 0.00936° |
| 原侧视 + 东南高位 | 12 / 12 | 0.03094 mm | 0.00936° |

模拟单路失效时，从观测调用中移除一路，另一路独立解算。双路正常时，原守卫先检查绝对位姿是否一致，再按拟合残差选取同相机结果，12 站均选中东南高位。备用视角最大名义余量高估为 X 0.01244 mm、Y 0.01297 mm。确认批次的诊断界限为 0.12 mm 相对位置和 0.15° 相对角度。 [逐站误差与选路](../evidence/20261208_ocm_dual_view/summary.json)

## 失效注入与 C5

- 双路 RGB 同时遮挡时，12/12 站返回 `MARKERS_UNAVAILABLE`。副相机外参沿基座 X 偏移 0.5 mm 时，12/12 站仍得到有效同相机观测。将该偏移增至 3 mm，双路并用时 12/12 站返回 `VIEW_DISAGREEMENT`。
- 只保留偏移 3 mm 的副相机时，12/12 个相对位姿仍通过原观测质量检查。相对位置误差最大为 0.03094 mm，夹具在基座坐标系中的位置误差最大为 3.036 mm。单相机同时观察两目标时，公共平移外参偏差在相对变换中抵消。单路观测缺少双视角绝对位置交叉核验。
- 三组 30 mm 站在原 C5 预算下都返回 `NO_POSITIVE_ALIGNMENT_MARGIN`。新组合在三站的 X 余量为 −0.504 至 −0.432 mm，Y 余量为 −0.252 至 −0.239 mm。整个试验的入槽命令为 0。

本轮验证了同一仿真模型与标记条件下的**站位观测冗余**。相机共同遮挡的空间范围、站位间连续切换、失效后闭环运动、30 mm 以下和接触任务仍待分别验证。 [九项证据检查](../evidence/20261208_ocm_dual_view/summary.json)

## 复现

使用许可 rjx 网格及 EGL，指定三个独立的新输出目录。可用上一专项的原始进场包作为 `BASELINE`。分析同时检查冻结路径的仿真物理哈希、四站真值、最低空气间隙及末端 C5 判定。源码基底为上一专项 Simulation PR #36 的 `32c4d2f`。

```sh
export MUJOCO_GL=egl
python scripts/ocm_preinsert_approach.py --out "$BASELINE"
python scripts/ocm_dual_view.py --phase screen --out "$SCREEN"
BACKUP="$(python scripts/ocm_dual_view_analysis.py --screen "$SCREEN")"
python scripts/ocm_dual_view.py --phase confirm --backup "$BACKUP" --out "$CONFIRM"
python scripts/ocm_dual_view_analysis.py --screen "$SCREEN" --confirm "$CONFIRM" \
  --baseline "$BASELINE" --out "$CONFIRM/summary.json"
bash scripts/check_repo_gate.sh
```
