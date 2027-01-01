# jcheng-simulation

**简体中文** | [English](README.md)

JCHENG 生态的离线仿真被控对象。它是一个**多机器人引擎**：一套实现、一个设备目录、两种后端。
每个设备由 `robots/<id>/robot.yaml` 描述；`robot.launch.py robot:=<id>` 依据 profile 构建
确定性 mock 植物或 Gazebo Harmonic 植物。一切都限制在 ROS 域 43。不打开设备、不加入域
0/41/42，也绝不向真实系统层发送运动命令。

> 状态：**实验性**，截至 2026-12-06，v0.2.0 release candidate，pin
> `jcheng-interfaces` v0.3.0，离线仿真部分验证。mock 与 Gazebo 后端已在
> Jazzy/Harmonic 上通过离线运行，CI 也已固定 Jazzy 镜像与 Python 3.12
> （2026-11-28），但这里没有任何硬件验证：几何是简化的临时模型，没有第二个夹爪
> 手指、深度流或移动底盘。目录中已有三个机器人；新增设备只需一个目录加一份
> profile —— 见 [docs/MULTI_ROBOT.md](docs/MULTI_ROBOT.md)。已吸收的 **PiPER X
> MuJoCo replay / RL / DSRL** 流水线为离线能力：`--scene-variant analysis` 会把
> 128×86×44 mm 盒 / 28.5 mm 垫片的分析场景生成到
> `runs/<out>/scene_analysis` 并编译，因此从仓库树完整回放 101 集现在复现
> 64 抓取 / 68 放置 / 0 掉落 / 0 错误，并与 2026-12-03 运行逐集一致（状态、
> 抓/放、t_c/t_g、抬升、接触帧、垫片距离）。仓库内基线场景是 124×82×45 /
> 25 mm，其全 101 结果仍未测量（仅 ep0 1/1 烟测）；64/101 只适用于分析变体。
> 这仍是离线仿真，不是硬件验证。
> 本文为英文主文档的中文对照；如有歧义，以英文版为准。

## PiPER X 仿真证据（2026-12-08，2026-12-16 同步）

[RGB-D 余量压力测试与夹具深度诊断](https://github.com/JCHENG-Robotics/jcheng-simulation/blob/d050e1e5b023cff7efec913f6e9fb2fcbd78fd41/docs/OCM-C5-FIXTURE-DEPTH-CHECK.md)已于 2026-12-10 随 [#45](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/45) 进入 Simulation 主线。离线诊断覆盖 520 组回放，标记此前全部 13 个超出余量的案例，40 张干净帧均通过。C5 仍受阻，实机相机标定与插入待验证。

2026-12-16 同步。自 2026-12-10 同步以来唯一变更是上方已合并的 RGB-D 余量压力
测试与夹具深度诊断（PR #45，由 PR #49 记录）。仓库门禁：**272 通过、9 跳过**
（2026-12-16 本地运行）；64 份文档相对链接均可解析。全部仍为离线 MuJoCo 与仿真
运动指令，未打开任何设备；C5 仍受阻，实机相机标定与插入仍未验证。


以下全部是工作站上的离线仿真，运动指令也来自仿真。没有打开任何设备，也没有真实硬件运动。

- **OCM 入槽前链路**（MuJoCo 3.17.0、EGL，带标记相机的仿真 PiPER X CRM 夹具）。六个连续专项依次完成：同相机位姿选择、托盘调平、80/60/40/30 mm 悬空站位下降、增加备用视角、主副相机闭环接管、用独立第三视角核验夹具基准，最后给每路相机独立的时钟偏移与漂移（+85/−70/+35 ms，140/−180/+90 ppm）。各专项规模分别记录：进场 9 次试次（最低空气间隙 30.725 mm）、双视角 12 个站位核验、接管 15 次试次（3 次主相机失效，每次由副相机执行 11 个窗口）、夹具核验 12 次试次、异步 13 次试次（取样 25/32/40 ms，帧龄上限 50 ms）、时钟区间 13 个工况、几何预算中 13 个主线试次里 8 个有可评分端点。所有专项都在入槽前被阻断（13/13 试次），**入槽命令为 0**；其中 8 个可评分几何端点返回 `NO_POSITIVE_ALIGNMENT_MARGIN`，其余 5 个分别因 `C4_LEVEL_D_NOT_MET`（1 个）和 `WITNESS_TIME_OR_VISIBILITY_UNAVAILABLE`（4 个）停止。实测槽口 129×87 mm，每侧余隙 0.50 mm，而观测预算为 0.727–0.738 mm，X 轴余量因此为 −0.555 至 −0.481 mm。仅调平可把名义倾斜从 2.097° 降到 0.144°（XY 0.191 mm），扣除预算后仍是 −0.449/−0.270 mm。
- **GSH C5 入座**（MuJoCo 3.3.7、1 ms 步长、固定 CRM 夹具）：负边缘 24 工况网格中，对照组在 0 mm 偏差下入座 18/24、在 +0.010 mm 下 14/24；世界 X 轴入座反馈两组均为 24/24。中央与正边缘 12 工况网格两组均为 12/12。真实复现仍待进行。
- **KIC G1.2**：图像去重（586 次丢弃、94 个唯一状态）、双臂审计仍为部分完成、Gazebo 8.15.0 Bullet-Featherstone 的 34 工况关节状态快照核验通过（手臂读数误差 1.04e-7 rad），原生夹爪 mimic 在 Bullet Featherstone 通过、在 DART 失败。G2 离线就绪度为 PARTIAL，物理标定为 NO，K2/K3 仍 BLOCKED。
- **DTC-CRM C2–C5**（MuJoCo 3.17）：C2 每组扫描 16 对接触，C3 在 6 组中 5 组成功抬升（失败组为摩擦 0.20、闭合量 0.04），C4 运输误差 7.12 mm（阈值 0.40 mm），C5 未能入座（高出 2.45 mm），27 个搬运场景均未达到 0.40 mm。这些力与余量快照产生于 2026-12-08 评审修正之前，引用前必须重新测量。
- [Isaac Sim 诊断](https://github.com/JCHENG-Robotics/jcheng-simulation/pull/22)在干净安装后仍受阻。

## DTC 仿真证据（2026-12-07）

[DTC 报告](docs/DTC-20261206-G1-REPORT.md)记录实测几何建模、离线接触试验和 RTX 5090 上的 MuJoCo 渲染。Isaac Sim 启动仍受阻。

## 范围与边界

| 项 | 本仓库 |
|---|---|
| 层 | SIM（离线，位于 L0–L4 运行时依赖图之外） |
| 域 | **仅 43**。每个 launch 拒绝其他任何 `ROS_DOMAIN_ID`。 |
| 输入 | Mock：profile 的 `joint_command`（`sensor_msgs/JointState` 位置设定值）。Gazebo：`/sim/<controller>/follow_joint_trajectory`。 |
| 输出 | `/sim/joint_states`、profile 声明的传感器话题（ArmPi：`/sim/scan`、`/sim/camera/image`、`/sim/camera/camera_info`）、`/sim/truth/source`；Gazebo 还会发布 `/clock`。 |
| 硬件访问 | `none`（`capability.yaml`） |
| 拥有设备 | 无。没有 `/dev/*`、串口、CAN、GPIO 或相机设备。 |
| 运动授权 | 对真实硬件无。植物只做仿真，绝不是 `jcheng-system` 的 `motion_source`。 |
| 禁止 | 域 0/41/42、厂商话题、设备访问、真实运动、厂商网格、模型权重。 |

植物的每个**数据**话题都是 `/clock` 或位于 `/sim/` 下；标准 ROS 话题 `/tf`、
`/tf_static`、`/rosout`、`/parameter_events` 与 `/robot_description` 也会存在。
`/sim/truth/source` 携带字面量 `simulated`；从本仓库读到的一切都是**仿真真值**，
不是测量值。mock 与 Gazebo 结果从不作为硬件验证报告。

## 机器人目录

| Id | 模型 | 后端 | 命令关节 | 传感器 | 用途 |
|---|---|---|---|---|---|
| `armpi_ultra` | ArmPi Ultra 简化 5 自由度模型 | mock、gz | `joint1…joint5`、`r_joint` | LiDAR、腕部相机 | 生态植物：扫描、相机、限位、真值 |
| `gate2_arm` | 迁移的 2 自由度 Gate-2 机械臂 | mock、gz | `joint1`、`joint2` | 无 | `ros2_control` 接线、控制器配置、fail-closed 启动 |
| `piper_x` | Piper X 6 自由度 + 平行夹爪（外部 MIT URDF） | mock、gz | `joint1…joint6`、`gripper` | 无 | 外部资产示例；真实厂商描述保留在仓库外 |

`piper_x` 需要已物化的资产包（`JCHENG_ASSET_ROOT`）及其 ament prefix；缺失时它仍会被
目录收录并通过校验，但拒绝启动。见 [docs/robots/piper_x/](docs/robots/piper_x/README.md)。

另一条 MuJoCo 流水线 [`pipelines/dual_nero_mujoco/`](pipelines/dual_nero_mujoco/README.md)
用于检查两台对向安装的 AgileX NERO 的安装净空与碰撞。它只离线运行，不在机器人目录中，
也不发布 ROS 话题。

`/sim` 命名、`jcheng-sim` Gazebo 分区与域 43 对每个机器人都适用。**一次只运行一个
植物**：每个植物都占用 `/sim/controller_manager` 及其控制器 action。Gazebo 后端发布
`/sim/truth/source`，mock 后端也发布。

### 新增设备

1. 新建 `ros2_ws/src/jcheng_simulation_robots/robots/<id>/`，放入 `robot.yaml`、纯文本
   URDF 和控制器 YAML。
2. 让 `model.urdf` 指向 URDF（相对路径、绝对路径，或用 `$JCHENG_ASSET_ROOT` 指向仓库外
   的资产包）。
3. 运行 `bash scripts/check_repo_gate.sh`；它会校验每个 profile 以及 URDF/控制器一致性。

不需要复制任何 Python、launch 或测试文件。schema 参考、示例与资产规则见
[docs/MULTI_ROBOT.md](docs/MULTI_ROBOT.md)。

### 清单说明

`capability-manifest.v1`（interfaces v0.3.0）仍把 `runtime.ros_domains` 钉死为
`[42]`，并要求 `safety.requires_lease: true`。本仓库是**离线植物**，因此有意声明
`ros_domains: [43]`、`requires_lease: false`、`safety.class: offline`。该偏差由
`tests/test_contract.py` 显式断言，并在 [ROADMAP.md](ROADMAP.md) 的 M3 中跟踪；
它不是静默的 schema 违规。

## 仓库结构

```text
jcheng-simulation/
├── capability.yaml                 # 离线清单；域 43
├── docs/                           # 架构、多机器人 schema、模型、ADR
├── evidence/20261126_offline_validation/
├── evidence/20261126_migrated_arm/
├── evidence/20261126_multi_robot_engine/
├── scripts/check_repo_gate.sh
├── tests/                          # 契约、目录、边界、植物、扫描、文档
└── ros2_ws/src/
    ├── jcheng_simulation_robots/    # 引擎本体
    │   ├── jcheng_simulation_robots/  # profile、控制器配置、植物、扫描
    │   ├── launch/robot.launch.py     # robot:=...，backend:=mock|gz
    │   ├── launch/display.launch.py   # RViz，gui:=true
    │   ├── robots/armpi_ultra/        # profile + URDF + 控制器 + 世界 + bridge
    │   ├── robots/gate2_arm/          # profile + URDF + 控制器配置 + 世界
    │   ├── robots/piper_x/            # profile + wrapper + 控制器 + 世界（外部模型）
    │   └── test/test_engine.py
    ├── jcheng_simulation_bringup/   # 兼容入口：ArmPi
    └── jcheng_simulation_arm/       # 兼容入口：Gate-2 机械臂
```

## 依赖

- **仿真主机：** ROS 2 Jazzy 与 Gazebo Sim（Harmonic，`gz sim` 8.x），用于 `gz`
  后端。主机是操作员笔记本/工作站，不是机器人。
- **Mock 后端：** 具有 `rclpy`、`sensor_msgs`、`std_msgs` 的 ROS 2；不需要 Gazebo。
- **Gazebo 后端软件包：** `ros_gz_sim`、`ros_gz_bridge`、`gz_ros2_control`、
  `joint_state_broadcaster`、`joint_trajectory_controller`、
  `robot_state_publisher`、`xacro`。
- **引擎构建/测试：** `ament_cmake_python`；`joint_state_publisher_gui` 与 `rviz2`
  仅用于 `display.launch.py gui:=true`。
- **契约：** `jcheng-interfaces` `>=0.3,<0.4`，契约哈希
  `sha256:8bc92d18a503ec54db443596eec232b5117f4c6d510f7493d4e107b93a5d3358`
  （2026-11-29 采纳）。域 43/offline 偏差不变，仍由 `tests/test_contract.py` 断言。
- 不需要也不访问硬件。机器人上的 Humble 栈不被本仓库使用。

## 快速开始

```bash
cd jcheng-simulation
colcon build --base-paths ros2_ws/src \
  --packages-select jcheng_simulation_robots \
                   jcheng_simulation_bringup \
                   jcheng_simulation_arm
source install/setup.bash
```

### Mock 后端（确定性，无 Gazebo）

```bash
ros2 launch jcheng_simulation_robots robot.launch.py \
  robot:=armpi_ultra backend:=mock
```

在域 43 的另一个终端：

```bash
export ROS_DOMAIN_ID=43
ros2 topic list | grep /sim
ros2 topic echo /sim/truth/source --once          # data: simulated
ros2 topic pub --once /sim/joint_command sensor_msgs/msg/JointState \
  "{name: ['joint1','r_joint'], position: [0.5,-1.0]}"
ros2 topic echo /sim/joint_states --once
```

mock 植物把设定值夹到 profile 限位内，以受限速度移动，并在命令中断 500 ms 后保持最后
目标。profile 声明扫描时，它以 10 Hz 发布 360 束合成扫描；`gate2_arm` 未声明扫描。

### Gazebo 后端（默认 headless）

```bash
ros2 launch jcheng_simulation_robots robot.launch.py \
  robot:=armpi_ultra backend:=gz headless:=true
```

启动是 fail-closed 的：`spawn` → `joint_state_broadcaster` → `arm_controller` →
`gripper_controller`（即 profile 的 `startup_order`）。只有前一个进程以 0 退出，下一阶段
才启动；每阶段有墙钟截止时间（默认 60 秒）；支撑进程退出会关闭整个 launch。所选控制器
YAML、解析路径与 SHA-256 会在 Gazebo 启动前写入日志。

```bash
export ROS_DOMAIN_ID=43
ros2 action send_goal /sim/arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1,joint2,joint3,joint4,joint5],
     points: [{positions: [0.3,0.2,-0.2,0.1,0.0],
               time_from_start: {sec: 2, nanosec: 0}}]}}"
```

GUI 运行传 `headless:=false`（CI 不使用）。launch 拒绝 `43` 以外的任何
`domain_id`；不要覆盖域。

### 2 自由度机械臂

先停掉 ArmPi 植物：两者都占用 `/sim/controller_manager`。

```bash
ros2 launch jcheng_simulation_robots robot.launch.py \
  robot:=gate2_arm backend:=gz headless:=true
```

```bash
export ROS_DOMAIN_ID=43
ros2 action send_goal /sim/arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2],
     points: [{positions: [0.3, -0.2],
               time_from_start: {sec: 3, nanosec: 0}}]}}"
```

`controller_profile:=gain_0p1|gain_0p2` 选择 profile 声明的另一份控制器 YAML（V2 配置
设置 `gz_ros2_control` 的 `position_proportional_gain`）。`controller_config:=<path>`
可覆盖 YAML（绝对路径或机器人目录相对路径），启动前做 schema 校验。

### 显示

```bash
ros2 launch jcheng_simulation_robots display.launch.py robot:=gate2_arm gui:=true
```

显示始终留在域 43，仿真的机器人 TF 不会出现在机器人图里。

### 兼容入口

旧命令仍然可用；它们以固定机器人 id 包含引擎：

```bash
ros2 launch jcheng_simulation_bringup sim.launch.py backend:=mock
ros2 launch jcheng_simulation_arm gazebo.launch.py
```

新工作请优先使用引擎形式。

## 测试

```bash
python3 -m pytest -q tests
python3 -m pytest -q ros2_ws/src/jcheng_simulation_robots/test
bash scripts/check_repo_gate.sh
```

仓库测试覆盖清单契约、机器人目录与 profile schema、域隔离、无硬件/厂商资产扫描、
关节/扫描模型、profile 与 URDF/控制器 YAML 的限位一致性、fail-closed launch 接线，
以及文档集。引擎包测试覆盖严格的控制器配置选择器；其中 launch 接线用例只在 ROS 2
已 source 时运行，否则跳过。

## 验证状态

| 声明 | 级别 | 结果 | 证据 |
|---|---|---|---|
| 契约、目录、边界与单元测试 | L0/L1 | 通过（gate 环境 272 通过、9 跳过，2026-12-16） | `tests/` |
| 契约 pin `jcheng-interfaces` `>=0.3,<0.4` | L0 | 通过（2026-11-29） | `capability.yaml`；`tests/test_contract.py` |
| PiPER X MuJoCo replay/RL/DSRL 流水线 | L1 | 通过（离线）：1124-100 上 64/101 抓取、68/101 放置（分析场景）；原始 `action` 0/9 | `pipelines/piper_x_mujoco/` |
| PiPER X MuJoCo 基线场景全 101 | L1 | 未重测：仓库内 124×82×45 场景仅 ep0 1/1 烟测 | `pipelines/piper_x_mujoco/README.md` |
| 双臂 NERO 布局与碰撞扫描（MuJoCo 4.2.0） | L1 | 部分验证（离线）：简化碰撞体；10,000 组随机姿态中臂与顶架接触率为 5.97%（`box_frame`）和 0.00%（`bridge`） | `pipelines/dual_nero_mujoco/`；`tests/test_dual_nero_layout.py` |
| 仓库 gate（全部目录 profile） | L0 | 通过（3 个机器人、4 个控制器 profile） | `scripts/check_repo_gate.sh` |
| 目录 URDF/SDF（全部机器人） | L0 | 通过（armpi_ultra、gate2_arm、piper_x 外部资产） | [证据](evidence/20261126_multi_robot_engine/README.md) |
| `armpi_ultra` mock 后端端到端 | L2 | 通过 | 同上 |
| `armpi_ultra` Gazebo 后端与 JTC 轨迹 | L2 | 通过 | 同上 |
| `gate2_arm` Gazebo 后端与 JTC 轨迹 | L2 | 通过 | 同上 |
| `piper_x` mock 后端（7 关节、真值） | L2 | 通过 | 同上 |
| `piper_x` Gazebo 后端（外部 MIT 模型，arm + gripper 目标） | L2 | 部分验证（跟踪精度未标定） | 同上 |
| 早期单包运行 | L2 | 历史记录 | [2026-11-26 离线验证](evidence/20261126_offline_validation/README.md)、[迁移机械臂](evidence/20261126_migrated_arm/README.md) |
| 硬件验证 | L5 | **不适用** | 不存在硬件路径 |

Gazebo 运行发生在操作员主机的 Jazzy/Harmonic 上，不在机器人上。未命令任何硬件
运动。完整报告：[ACCEPTANCE.md](ACCEPTANCE.md)。

## 相关仓库

- `JCHENG-Robotics/jcheng-interfaces` — 契约 schema、哈希与证据记录 schema。
- `JCHENG-Robotics/jcheng-system` — 安全、控制权、运动与硬件桥；它也在域 43 上
  拥有场景运行器 `jcheng_testkit`。
- `JCHENG-Robotics/jcheng-perception` — 建议性感知；未来集成中会消费仿真传感器流。
- `JCHENG-Robotics/jcheng-ops` — 运维；与仿真无关。
- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — 为什么它是独立 SIM 层，以及引擎如何
  保持在运行时图之外。

## 许可

MIT，见 [LICENSE](LICENSE)。**不包括** `pipelines/piper_x_mujoco/rjx/mujoco/` 与
`pipelines/piper_x_mujoco/wyt/mujoco/`：这两个目录源自没有许可证的 `agx_arm_sim`，
本仓库不授予其任何许可。从 MIT 许可的 `jcheng-manipulation` 基线迁移的
代码保留其 MIT 声明，见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)；仓库中
不含任何厂商资产。依赖清单见 [LICENSE-REVIEW.md](LICENSE-REVIEW.md)。
