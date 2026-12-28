# 双臂 AgileX NERO + `agx_gripper` MuJoCo 物理仿真与自碰撞扫描报告

- **MuJoCo 版本**：`4.2.0`
- **运行时长**：`1.68 s`
- **场景模型**：`sim/mjcf/dual_nero_scene.xml`（四角框式 `box_frame`）与 `sim/mjcf/dual_nero_bridge.xml`（门字桥架 `bridge`）
- **注意**：碰撞体为基于官方 URDF 尺寸构建的轻量化包络（`box`/`cylinder`/`capsule`），结果适合做安装净空、双臂重叠与软限位规划验证；精密贴身避障建议后续导入官方 STL/convex-hull 复核。

## 1. 动力学仿真测试（`mj_step`, `dt=0.002s`, `2.0s`）

| 场景 | 测试工况 | 稳定无 NaN | 最大稳态关节误差 (deg) | 指尖间距 (mm) | 最大穿透 (mm) | 最大接触力 (N) | 碰撞类别 |
| :--- | :--- | :---: | :---: | ---: | ---: | ---: | :--- |
| `box_frame` | `zero_vertical` | 是 | 0.009 | 1084.7 | 0.00 | 0.0 | 无 |
| `box_frame` | `work_grasp` | 是 | 3.684 | 527.9 | -47.92 | 425.7 | arm_table:60 |
| `box_frame` | `horizontal_reach_collision` | 是 | 28.659 | 45.8 | -37.33 | 1270.3 | arm_arm:739, self_collision:13 |
| `bridge` | `zero_vertical` | 是 | 0.009 | 1084.7 | 0.00 | 0.0 | 无 |
| `bridge` | `work_grasp` | 是 | 3.684 | 527.9 | -47.92 | 425.7 | arm_table:60 |
| `bridge` | `horizontal_reach_collision` | 是 | 28.659 | 45.8 | -37.33 | 1270.3 | arm_arm:739, self_collision:13 |

## 2. 全限位批量碰撞扫描（10,000 组随机双臂姿态 + 181 点 `q2` 扫掠）

| 指标 | 四角框式 (`box_frame`) | 门字桥架 (`bridge`) |
| :--- | ---: | ---: |
| 碰撞率 `arm_arm` (%) | 0.04% | 0.04% |
| 碰撞率 `arm_gantry` (%) | 5.97% | 0.00% |
| 碰撞率 `arm_table` (%) | 9.77% | 9.77% |
| 碰撞率 `self_collision` (%) | 0.01% | 0.01% |
| `q2` 极值扫掠撞顶架次数 | 0 | 0 |
| `q2` 极值扫掠撞顶相机次数 | 0 | 0 |
| 随机采样指尖最大 `Z` (mm) | 896.89 | 896.89 |
| `q2` 扫掠指尖最大 `Z` (mm) | 905.01 | 905.01 |
| 臂-臂互撞时 `arm1` 最小指尖 `Y` (mm) | 599.76 | 599.76 |
| 仅限指尖 `Y1≤570 / Y2≥630` 样本数 | 8918 | 8918 |
| 上述规则下仍发生互撞数 | 0 | 0 |

## 3. 高频碰撞几何对 Top 12（四角框式 `box_frame`）

- `[arm_table] table <-> arm1_finger2_geom`：1402 次
- `[arm_table] table <-> arm1_finger1_geom`：1400 次
- `[arm_table] table <-> arm2_finger2_geom`：1322 次
- `[arm_table] table <-> arm2_finger1_geom`：1314 次
- `[arm_table] table <-> arm1_gripper_base_box_1`：1302 次
- `[arm_table] table <-> arm2_gripper_base_box_1`：1262 次
- `[arm_table] table <-> arm2_gripper_base_box_0`：1256 次
- `[arm_table] table <-> arm1_gripper_base_box_0`：1243 次
- `[arm_table] arm2_link6_cylinder_0 <-> table`：293 次
- `[arm_table] arm2_link4_capsule_0 <-> table`：282 次
- `[arm_table] arm2_flange_link_cylinder_0 <-> table`：273 次
- `[arm_table] arm2_link5_cylinder_0 <-> table`：272 次
