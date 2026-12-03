# piper_x · MuJoCo 模型

由 `agx_arm_urdf` 仓库的 URDF/xacro 转换得到的 MuJoCo 仿真工程。

```
mujoco/
├── config/
│   └── sim_config.py          # ★ 唯一参数文件（摩擦/刚度/力限/随机化）
├── scripts/
│   ├── build_scene.py         # URDF → MJCF 场景（读 config）
│   ├── expand_gripper.py      # 展开 xacro（不需要 ROS）
│   ├── view.py                # 交互式 viewer
│   └── render.py              # 离屏渲染到 renders/
├── models/                    # 生成产物，勿手改
│   ├── piper_x.xml
│   └── piper_x_gripper.xml
├── build/                     # 中间产物（*_stl.urdf / *_raw.xml）
├── renders/                   # render.py 的输出（按需生成）
└── docs/                      # 全部文档（入口 docs/README.md）
```

## 为什么需要转换

URDF 的 visual 网格是 SolidWorks 导出的 `.dae`，MuJoCo 只支持 `OBJ / STL`。
`build_scene.py` 的做法：

1. `package://` 改成本地路径；
2. `meshes/dae/*.dae` 换成同目录的 `meshes/*.stl`；
3. 交给 MuJoCo 自带的 URDF 编译器 → 关节原点/旋转/惯量是精确的；
4. 补地面、灯光、材质、执行器，导出 MJCF。

## 夹爪

`expand_gripper.py` 把 `piper_x_with_gripper_description.xacro` 展开成纯 URDF
（只有一句 include，不需要装 ROS/xacro）。

两个坑：

- `gripper_link` 是**没有 inertial 的空 link**（只承载 prismatic 行程），
  MuJoCo 要求可动 body 有正质量，展开时补了 0.02 kg 占位惯量；
- URDF 用 `<mimic>` 让两指跟随 `gripper`，MuJoCo 不认，改写成两条 equality：
  `gripper_joint1 = 0.5*gripper`、`gripper_joint2 = -0.5*gripper`。

**夹爪只用裸手指模型**：碰撞就是 URDF 的手指网格，不额外加指垫。
理由：碰撞体一旦超出视觉模型，就会产生真机上不存在的接触面，训练数据不可迁移。
若真机确实贴了橡胶垫，应把垫子作为零件写进 URDF（视觉+碰撞一起加）。

## 参数集中管理：`config/sim_config.py`

所有可调数值只在这个文件里，脚本都从它读。改完参数要重新生成：

```bash
python scripts/build_scene.py --all
```

| 分组 | 关键值 | 说明 |
| --- | --- | --- |
| `physics` | timestep 0.001, implicitfast, elliptic | 实测稳定 |
| `arm` | kp=35, kv=3, forcerange=±100, damping=0.6 | 位置伺服 |
| `gripper` | kp=200, kv=5, **forcerange=±20 N**, 开度 0~0.05 m | 待实测 |
| `friction` | 手指 0.8 / 连杆 0.6 / 地面 1.0 | 橡胶-塑料量级 |
| `contact` | condim=3 | |
| `exclude` | base_link ↔ link1 | CAD 过盈 6 mm |
| `pose` | 展示姿态 / 夹爪 30 mm | |
| `object` | 30 mm 立方 / 50 g / μ=0.8 | 测试基准物块 |
| `randomization` | μ 0.4~1.0、质量 ±20%、夹持力 0.7~1.0、延迟 0~2 步 | 训练用 |

文件末尾 `CALIBRATION_TODO` 写明哪三项要去真机量、量完改哪个字段。

## 场景（桌子 + 目标抓取物）

`scripts/make_scene.py` 读 `models/piper_x_gripper.xml`，往 `worldbody` 里追加桌子与物块，
生成 `scenes/table_grasp.xml`。**不用 MJCF 的 `<include>`**：被包含的 `<compiler meshdir>`
不会跟着文件解析，网格路径会错。

| config 字段 | 说明 |
| --- | --- |
| `scene.robot_mount` | `"table"` 机械臂装在桌面上 / `"floor"` 放在地面 |
| `scene.robot_xy` | 装桌面时的 (x, y)，z 自动取桌面高度 |
| `scene.table.*` | 桌面中心、高度、半尺寸、板厚、腿粗、颜色 |
| `object.pos` | 物块 (x, y)，z 自动贴桌面 |
| `scene.camera` | viewer 初始视角 |

桌子由 **5 个 box** 组成：1 块桌面 + 4 条腿（腿高 = 桌面高度 − 板厚，位置内缩一个腿宽）。

```bash
python scripts/make_scene.py      # 生成/更新场景，并自动做落体自检
python scripts/view.py --scene    # 打开场景
python scripts/render.py --scene  # 离屏出图到 renders/
```

自检会打印：物块稳定高度（应等于 桌面高度 + 半边长）、到基座水平距离、到肩关节距离
（臂展约 600 mm，建议 < 500）。

## 用法

> 完整命令、改参数流程、常见问题见 [使用手册.md](使用手册.md)。


```bash
conda activate mujoco
cd ~/rjx/piper_x/mujoco

python scripts/build_scene.py --all     # 生成两个模型
python scripts/view.py --gripper        # 看手臂+夹爪（需要 DISPLAY）
python scripts/view.py --headless       # 只做加载自检
python scripts/render.py --gripper      # 离屏出图到 renders/

DISPLAY=:0 python scripts/view.py --gripper   # 直接显示在物理屏幕
```

## 模型参数

关节限位来自 URDF：

| 关节 | 限位 (rad) | 说明 |
| --- | --- | --- |
| joint1 | -2.618 ~ 2.618 | 底座回转 |
| joint2 | 0 ~ 3.142 | 大臂 |
| joint3 | -2.967 ~ 0 | 小臂 |
| joint4 | -1.553 ~ 1.553 | 腕部回转 |
| joint5 | -1.553 ~ 1.553 | 腕部摆动 |
| joint6 | -2.967 ~ 2.967 | 末端法兰旋转 |
| gripper | 0 ~ 0.05 m | 夹爪开度（位置伺服，ctrl 即开口） |

实测：夹爪指令 → 两指最小间距严格 1:1（0→0、20→20、40→40、60→60 mm）；
手指内表面与开合方向夹角 2.47°；总质量 手臂 4.317 kg / 带夹爪 4.877 kg。

## 已知问题

- 夹爪测试目前是"放个方块 + 拉一下"的粗测：物块放下时留了 3.5 mm 间隙，
  闭合前会先自由下落，滑移量主要来自这个间隙，不是接触几何。
  正式评估需要物块零间隙预置 + 力/位移曲线。
- 与真机还差三项标定：手指间距（卡尺）、摩擦系数（拉拽）、最大夹持力（力计）。
