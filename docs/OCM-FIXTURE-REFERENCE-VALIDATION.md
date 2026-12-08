# OCM 进场夹具基准的独立视角核验

2026-12-08 · PiPER X CRM · MuJoCo 3.17.0 / EGL

前一阶段在 80 mm 站用主、副相机建立固定夹具基准，后续用该基准检查相机接管。若两路相机在建立基准时具有相同的外参偏差，双视角一致性和相对位姿均可能保留同一个错误。本轮增加只观测夹具的第三 RGB-D 视角，在同一仿真状态下独立解算夹具基座位姿。第三路结果用于准入检查，进场命令继续来自原主、副相机的同相机托盘与槽估计。 [闭环接管基线](OCM-VIEW-HANDOVER-VALIDATION.md)

## 机位与准入

在名义 `center_step` 工况筛选新增五个机位及原顶视。原顶视单独观测夹具的覆盖为 0/4，两个低位候选覆盖 4/4。按完整覆盖、最大位置误差排序，选中低位南侧 `south_low`。其安装位置为 (0.260, −0.620, 0.170) m，朝向 (0.190, 0, 0.025) m，夹具位置误差最大 0.277 mm、角度误差最大 0.0201°。选定后固定机位，用名义工况和另外两组工况确认。仿真为第三路单独提供外参，三路仍共享同一夹具标记体系、模型和时钟。

从 80 mm 站开始，每个 0.55 s 进场窗口检查独立夹具观测。控制相机解算出的夹具与第三路之间允许 1.0 mm 平移和 0.25° 旋转差异。任一可用控制视角超界或第三路缺测时停止，原双视角守卫和冻结基准检查继续执行。托盘和夹具的仿真真值用于评分与原物理守卫。 [机位筛选和试次哈希](../evidence/20261208_ocm_fixture_reference/summary.json)

## 共模偏移与缺测

正式确认共 12 个物理试次。三个无故障工况均完成四站，共 63 帧夹具独立观测全部有效。四站真值与上一轮冻结路径逐项一致。另有一路主相机失效试次按原接管规则交给副相机，独立夹具检查持续有效。

| 扰动 | 实测结果 |
|---|---|
| 主、副相机都平移 +3 mm，使用原双路基准 | 两个对照均完成进场。控制相机估计夹具的基座位置误差最大 3.086 mm，相对位置误差最大 0.037 mm。 |
| 主、副相机都平移 +3 mm，启用独立核验 | 三个工况均在建立基准前停止，实际间隙 80.780–80.791 mm。主、副测得的夹具与第三路分别相差 3.003、2.947 mm，未发出下一条下降命令。 |
| 主、副相机都平移 +0.5 mm，启用独立核验 | 名义工况完成进场，夹具基座位置误差最大 0.637 mm。 |
| 三路同时平移 +3 mm，启用独立核验 | 名义工况仍完成进场。控制、核验两路夹具基座误差分别达到 3.086、3.084 mm。 |
| 第三路在离开 60 mm 站后失效 | 约 58.3 mm 处停车，首个缺测时刻后无下降命令。 |

所有试次保持双侧夹持，托盘未触碰槽或地面，最低间隙 30.725 mm。原 C5 预检全程保留，12 个试次均未获入槽准入，入槽命令总数为 0。两路共模错误的可检性依赖第三路独立外参，所有相机共有的偏差仍需独立于这套 RGB-D 的测量证据。真实异步延迟、夹具改位和 30 mm 以下未纳入这批验证。 [逐试次结果与十项检查](../evidence/20261208_ocm_fixture_reference/summary.json)

## 进场基线的主线回归

在 Simulation 实际主线 `6b2754a` 上复跑上一轮名义下降、等时停留、遮挡和侧视失效四个试次。排除渲染估计的墙钟耗时后，四条结果与冻结记录逐项一致。 [主线与冻结产物校验和](../evidence/20261208_ocm_fixture_reference/summary.json)

## 复现

使用许可 rjx 网格、MuJoCo 3.17.0 和 EGL。分析器接收上一轮双视角正式确认的原始目录 `BASELINE`、最初进场冻结目录 `FROZEN`，以及主线名义回归目录 `MAIN`。在实际 Simulation main `6b2754a` 运行 `python scripts/ocm_preinsert_approach.py --case center_step --out "$MAIN"` 生成后者。本专项以包含已集成接管改动的上一轮分支 `dcf8eba` 为基底。

```sh
export MUJOCO_GL=egl
python scripts/ocm_fixture_reference.py --phase screen --out "$SCREEN"
WITNESS="$(python scripts/ocm_fixture_reference_analysis.py --screen "$SCREEN")"
mkdir -p "$CONFIRM"
for case in center_step y_pos held_view_xy; do
  python scripts/ocm_fixture_reference.py --phase confirm --case "$case" \
    --witness "$WITNESS" --out "$CONFIRM/$case"
done
python scripts/ocm_fixture_reference_analysis.py --screen "$SCREEN" --confirm "$CONFIRM" \
  --main "$MAIN" --frozen "$FROZEN" --baseline "$BASELINE" --out "$CONFIRM/summary.json"
bash scripts/check_repo_gate.sh
```
