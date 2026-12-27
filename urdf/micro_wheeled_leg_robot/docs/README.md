# Micro-Wheeled Leg Robot — URDF 模型说明

由 `OriginalRobotModel.stp`（双轮足 V2.2 开源版）通过 FreeCAD 26.3 无头脚本直接转换生成，面向 **Isaac Sim**（同时兼容 MuJoCo / ROS / PyBullet 等标准 URDF 工具链）。

---

## 1. 交付内容与目录结构

```
micro_wheeled_leg_robot/
├── micro_wheeled_leg_robot.urdf       # 主 URDF（9 links / 8 joints）
├── meshes/
│   └── visual/
│       ├── robot.mtl                  # 共用材质库（11 种材质）
│       ├── base_link.obj
│       ├── left_thigh_link.obj        right_thigh_link.obj
│       ├── left_pushrod_link.obj      right_pushrod_link.obj
│       ├── left_calf_link.obj         right_calf_link.obj
│       ├── left_wheel_link.obj        right_wheel_link.obj
├── docs/
│   ├── README.md                      # 本文件
│   ├── parameters.md                  # 关节 / 惯量 / 零件 / 碰撞 / 网格 参数总表
│   ├── preview_iso_front_left.png     # 零位姿态 4 视图预览
│   ├── preview_iso_rear_left.png
│   ├── preview_side_left.png
│   ├── preview_front.png
│   ├── preview_pose_extended.png      # 髋关节下限位（伸展）极限位姿
│   ├── preview_pose_squat.png         # 髋关节上限位（下蹲）极限位姿
│   ├── interference_clearance.png     # 真实网格间隙-髋角曲线（旧/新限位与接触起点）
│   └── kinematic_diagram.png          # 四连杆几何与运动学示意
├── robotcad/                          # RobotCAD (freecad.cross) 导入结果
│   ├── micro_wheeled_leg_robot.FCStd  # RobotCAD 打开后的 FreeCAD 文档（9 Link + 8 Joint）
│   ├── robotcad_import_info.json      # 导入后的 link/joint/驱动变量清单
│   ├── robotcad_zero_side.png / robotcad_zero_iso.png
│   ├── robotcad_squat_side.png / robotcad_squat_iso.png     # 下蹲位（hip +1.000°）
│   └── robotcad_extend_side.png / robotcad_extend_iso.png   # 伸展位（hip -35.156°）
└── sim/                               # RobotCAD 运动学仿真产物
    ├── simulation_report.json         # 统计摘要（RobotCAD 版本、实测范围、FK 误差）
    ├── sim_trajectory.csv             # 91 帧逐帧数据（关节角、轮轴/连杆位置、离地间隙）
    ├── robotcad_sim.gif               # 4.5 s / 20 fps 视口渲染动画
    ├── frames/frame_000.png … frame_090.png   # 逐帧原始渲染（640×480）
    ├── sim_joint_angles.png           # 髋/膝/副拉杆/轮 转角曲线
    ├── sim_height_workspace.png       # 机身离地间隙与轮轴轨迹
    └── sim_contact_sheet.png          # 6 个关键时刻拼图
```

URDF 内所有几何引用均为**相对路径**（`meshes/visual/xxx.obj`），移动时请整体移动 `micro_wheeled_leg_robot/` 目录，保持相对结构不变。

---

## 2. 坐标系、单位与命名约定

| 项目 | 约定 |
|---|---|
| 单位 | 米 / 千克 / 弧度 / 秒（URDF 标准） |
| 机器人根坐标系 | `+X` 前、`+Y` 左、`+Z` 上（右手系） |
| 世界原点 | 零位姿态下**地面**、轮轴正下方（轮轴中心高度 = 轮半径 0.0185 m） |
| 关节轴 | 所有 8 个关节轴均为 `0 1 0`（绕 +Y 俯仰/滚动，对应 CAD 的 Z 轴） |
| 命名 | 全小写 + 下划线；左右前缀 `left_` / `right_`；连杆后缀 `_link`，关节后缀 `_joint`；无空格/特殊字符 |
| 关节零位 | 由舵机机械限位 2048（≈0°）标定的几何位形；此时机身底面离地 39.4 mm（固件默认 height = 38 mm） |

CAD(mm) → URDF(m) 变换（由 STEP 根装配包围盒与轮轴/轮半径反推确定）：

```
X = -(x_cad - (-2.89)) * 1e-3     # +X 向前
Y =  (z_cad - 32.0)   * 1e-3      # +Y 向左
Z =  (y_cad - (-39.414)) * 1e-3   # +Z 向上，原点在地面
R_C2U = [[-1,0,0],[0,0,1],[0,1,0]]   # 惯量张量 I_urdf = R * I_cad * R^T
```

---

## 3. 运动学结构

```
base_link
├── left_hip_joint      (revolute,  Y) ──► left_thigh_link
│   └── left_knee_joint (revolute,  Y, mimic hip ×-2.145960) ──► left_calf_link
│       └── left_wheel_joint (continuous, Y) ──► left_wheel_link
├── left_pushrod_joint  (revolute,  Y, mimic hip ×0.949862)  ──► left_pushrod_link
├── right_hip_joint     (revolute,  Y) ──► right_thigh_link
│   └── right_knee_joint(revolute,  Y, mimic hip ×-2.145960) ──► right_calf_link
│       └── right_wheel_joint (continuous, Y) ──► right_wheel_link
└── right_pushrod_joint (revolute,  Y, mimic hip ×0.949862)  ──► right_pushrod_link
```

共 9 个 link、8 个 joint。每条腿是一个**四连杆闭链**（大腿-副拉杆-小腿-机身），URDF 树结构无法表达闭链，因此：

- 保留真实的主驱动链：`hip → thigh → knee → calf → wheel`；
- 副拉杆作为独立连杆 `pushrod_link` 挂到 `base_link` 上，用 `mimic` 跟随同侧 `hip_joint`（×0.949862），在仿真中视觉与碰撞上都保持与小腿枢轴 D 点贴合；
- `knee_joint` 用 `mimic` 跟随同侧 `hip_joint`（×-2.145960），使小腿姿态与真实四连杆一致。

> 每侧仅 **1 个独立驱动自由度（hip）** + **1 个连续轮转自由度（wheel）**，整机 `nq = 8`（4 个 mimic 关节不计入广义坐标）。

### 3.1 关节参数

| 关节 | 类型 | 父 → 子 | origin xyz (m) | 轴 | 限位 (rad) | 限位 (deg) | effort (N·m) | velocity (rad/s) | damping | friction | mimic |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `left_hip_joint` | revolute | base → left_thigh | 0.001904, 0.032100, 0.054914 | 0 1 0 | -0.613592 … 0.017453 | -35.156 … +1.000 | 0.4413 | 11.635 | 0.020 | 0.005 | — |
| `left_pushrod_joint` | revolute | base → left_pushrod | -0.015791, 0.041800, 0.071128 | 0 1 0 | -0.654000 … 0.070000 | -37.471 … +4.011 | 1.0 | 11.635 | 0.005 | 0.001 | `left_hip_joint` ×0.949862 |
| `left_knee_joint` | revolute | left_thigh → left_calf | -0.048638, 0.006500, -0.018640 | 0 1 0 | -0.096000 … 1.370000 | -5.500 … +78.495 | 1.0 | 11.635 | 0.010 | 0.002 | `left_hip_joint` ×-2.145960 |
| `left_wheel_joint` | continuous | left_calf → left_wheel | 0.046734, 0.005050, -0.017774 | 0 1 0 | — | — | 0.2 | 50.0 | 0.0005 | 0.0002 | — |
| `right_*` | 同左，Y 坐标取负（±0.0321 / ±0.0418 / ±0.0065 / ±0.00505） | | | | | | | | | | |

参数依据：
- 髋关节**下限位（伸展）**来自固件 `wl_pro_robot.ino`：`Position[0] ∈ [2110, 2510]`，中点 2048，8.4 步/mm，450 步对应 111.4°，换算 `2510→-35.156°`；`effort 0.4413 N·m` 为 STS3032 规格书 4.5 kgf·cm，`velocity 11.635 rad/s`（≈111 rpm，按 STS3032 规格书 0.1 s/60° 量级取整；固件串口舵机实际可达更高，仿真中可按需放宽）。
- 髋关节**上限位（下蹲）由干涉检查重新确定**：原固件值 +5.449°（tick 2110）下大腿与车轮、机身与小腿发生 1.0–1.5 mm 穿透（详见 3.3 节）；改为 **+1.000°** 后，真实网格最小间隙为 1.62 mm（线性 mimic）/ 1.48 mm（真实四连杆）（出现在机身–小腿；大腿–车轮为 2.24 / 2.06 mm），距接触起点（+1.9°…+2.1°）约 0.9°–1.1°。
- 膝/副拉杆限位 = 新髋限位下可达范围（线性 mimic 与真实四连杆两种角度取并集）向两侧各留约 3° 余量：膝可达 -2.37°…+75.44° → 限位 -5.500°…+78.495°；副拉杆可达 -34.53°…+0.95° → 限位 -37.471°…+4.011°，保证 mimic 目标始终落在限位内。
- 零位由 `README_CN.md` 中“STS3032 为 360° 总线舵机，机械限位校准 2048”确定；新限位下解析可达机身离地高度 **37.6–90.0 mm**（固件高度滑块 32–85 mm 中 32–37.6 mm 一段会干涉、不可达）。

### 3.2 四连杆几何与 mimic 近似误差

左腿侧视平面（mm，x 向前、z 向上）：

```
A(-4.794, 15.500)  髋关节（舵机输出轴）
B(12.901, 31.714)  机身副拉杆枢轴
C(43.844, -3.140)  膝关节
D(55.060,  1.126)  小腿副拉杆枢轴
E(-2.890, -20.914) 轮轴
AB = 24.000   AC = 52.087   BD = 52.087   CD = 12.000   CE = 50.060
```

用解析四连杆（D 为两圆交点）对比线性 mimic 近似，在髋关节全行程内：

| 指标 | 最大误差（全行程 -35.156°…+5.449°） | 新限位内（-35.156°…+1.000°） |
|---|---|---|
| 小腿绝对转角 | **2.04°**（发生在髋 +5.449° 下蹲端） | 1.40°（发生在 -35.156° 伸展端） |
| 副拉杆转角 | **1.14°** | 1.14°（发生在 -35.156° 伸展端） |
| 轮心（E 点）位置 | **1.78 mm** | ≤1.4 mm |

该误差对整机运动学/强化学习训练是可接受的；若需严格闭链，可在 Isaac Sim 中改用物理关节 + 自定义驱动，或参考 `work/build_robot.py` 中的解析式在控制器里直接计算。3.3 节的干涉检查同时用**线性 mimic 运动学**与**真实四连杆闭链运动学**两种角度分别验证，结论一致。

### 3.3 关节限位与连杆干涉检查

按原固件限位（hip -35.156°…+5.449°）对 URDF 的 9 个 link 做了两种粒度的干涉检查，并据此重新确定限位：

**方法**
1. **碰撞基元检查**（`work/check_interference.py`）：用 FreeCAD `Part` 按 URDF `<collision>` 的 box/cylinder 做两两布尔求交与 `distToShape`，扫描 hip 全行程（0.5° 步长，并向限位外各延伸 2°），另做左右腿 21×21 交叉扫描。
2. **真实 CAD 网格检查**（`work/check_visual_interference.py`）：直接取 `meshes/visual/*.obj`（原始 STEP 零件网格，未简化），numpy 网格宽相 + 三角形 SAT 精确求交，逐 0.5° 扫描并计算最小间隙；同时用真实四连杆闭链解析解（D 为两圆交点）复核接触起始角；车轮转角 0°/22.5°/45° 也做了抽查（车轮为轴对称件，无影响）。

**结果（旧限位，hip +5.449° 下蹲端）**

| 连杆对 | 性质 | 结果（真实网格） |
|---|---|---|
| `left_thigh_link` ↔ `left_wheel_link` | **运动干涉（仅下蹲侧）** | 接触起点 ≈ **+2.3°**（线性 mimic）/ **+2.0°**（真实四连杆）；旧限位 +5.449° 时穿透 **1.03–1.11 mm**（大腿 `thigh/thigh_cover` 与轮胎/电机转子） |
| `base_link` ↔ `left_calf_link` | **运动干涉（仅下蹲侧）** | 接触起点 ≈ **+2.1°** / **+1.9°**；旧限位时穿透 **1.42–1.66 mm**（机身碳板/底板与小腿 2208 电机底座） |
| `left_thigh_link` ↔ `left_pushrod_link` | 无干涉 | 全程最小间隙 0.99 mm（约 -16.5°），新限位内 ≥ 1.73 mm |
| `left_pushrod_link` ↔ `left_calf_link` | 枢轴装配重叠（与角度无关） | D 枢轴处 0.08–0.20 mm 重叠（副拉杆端部与 `bearing3_D/column_3mm_D/knee_pin` 压配），零位即存在，非运动干涉 |
| `base_link` ↔ `left_wheel_link`、`left_pushrod_link` ↔ `left_wheel_link` | 无干涉 | 全程间隙 > 4 mm |
| 左右腿之间（16 对） | 无干涉 | 21×21 组合全部无接触 |
| 相邻关节对（`base–thigh`、`base–pushrod`、`thigh–calf`、`calf–wheel`） | 枢轴配合 | 关节轴心处 0.03–0.32 mm 静态重叠（舵盘-舵机、轴承-销、电机转子-底座），与角度基本无关；`calf–wheel` 转子/轮胎间隙 0.13 mm |

> 结论：**大腿与车轮确实干涉**（旧限位下 1.0–1.1 mm 穿透），**机身与小腿也干涉**（1.4–1.7 mm 穿透）；其余非相邻连杆对无运动干涉；碰撞基元模型偏保守，旧限位下虽未穿透（体积交为 0）但最小间隙仅 0.6–0.8 mm，同样指向限位过松。

**新限位与余量**（`work/limits_margin.py` → `work/limits_margin_report.json`）

| 关节 | 旧限位 | 新限位 (rad) | 新限位 (deg) | 余量说明 |
|---|---|---|---|---|
| `left/right_hip_joint` 上限（下蹲） | +5.449° | **0.017453** | **+1.000°** | 距接触起点 0.9°–1.1°；限位处真实网格间隙：大腿–车轮 2.24 mm / 2.06 mm，机身–小腿 1.62 mm / 1.48 mm（线性 mimic / 真实四连杆）；碰撞基元最小间隙 1.1–4.4 mm |
| `left/right_hip_joint` 下限（伸展） | -35.156° | -0.613592（不变） | -35.156° | 全行程无干涉：大腿–副拉杆 1.73–2.40 mm，其余 > 4 mm |
| `left/right_knee_joint` | -13.739°…+75.447° | **-0.096000 … 1.370000** | **-5.500° … +78.495°** | 可达范围 -2.37°…+75.44°（线性 mimic 与真实四连杆并集），下/上余量 3.13° / 3.05° |
| `left/right_pushrod_joint` | -34.549°…+5.214° | **-0.654000 … 0.070000** | **-37.471° … +4.011°** | 可达范围 -34.53°…+0.95°，下/上余量 2.94° / 3.06° |
| `left/right_wheel_joint` | 连续 | 不变 | 不变 | 轴对称，旋转不影响干涉 |

下蹲端余量的选择：要求限位处真实网格间隙 ≥ 1 mm 且距接触起点 ≥ 0.8°，同时取整到 +1.000°；对应机身离地高度 37.6 mm（零位 39.41 mm）。曲线见 `interference_clearance.png`（左：URDF 线性 mimic；右：真实四连杆；绿色实线为新限位，红色虚线为旧限位）。

**重建与复核**：`build_robot.py` 中 `HIP_UPPER / KNEE_LOWER / KNEE_UPPER / PUSHROD_LOWER / PUSHROD_UPPER` 已更新并重建 URDF/网格，`validate_urdf.py` 104 项 0 错误；RobotCAD 文档（`FCStd`）、仿真（`sim/`）、关键位姿图（`robotcad/`）与预览图均按新限位重新生成。

---

## 4. 质量与惯量

- **总质量 0.321807 kg**（9 个 link 之和），全部由 STEP 实体体积/指定质量聚合得到，惯量先按各零件质心计算再平移（平行轴定理）合成到连杆质心。
- 质量来源分两类：
  1. **密度法**（`质量 = 体积 × 密度`）：碳纤维 1550、PA12 1010、POM 1410、钢 7850、铝 2700、PCB 1850、橡胶 1150 kg/m³；
  2. **指定质量法**（零件含电机/磁铁/电芯等异质材料，CAD 体积不代表真实质量）：STS3032 舵机 20.6 g/只（FEETECH 规格书）；Quanum 2208 云台电机 39 g/只 = 底座 23.8 g + 转子 15.2 g（底座归小腿、转子归车轮，按 `QUANUM_GIMBAL_MOTOR_2208_ASM` / `ASM001` 两个 solid 拆分）；电池 22 g（**假设值**）。
- 体积校验：57 个零件分配体积合计 124343.05 mm³，STEP 根装配体积 124170.42 mm³，差 172.6 mm³（0.14%，来自舵盘/销等少量重叠与覆盖范围微调）。

| link | 质量 (kg) | 质心（link 系, m） | 主要组成 |
|---|---|---|---|
| `base_link` | 0.192046 | 0.010862, -0.000001, 0.054631 | 钢前板 92.0 g、2×舵机 41.2 g、电池 22 g、ESP32 9.25 g、碳板 14.9 g、铝件/紧固件等 |
| `left/right_thigh_link` | 0.009283 | -0.012099, ±0.006470, -0.003029 | 大腿 3.28 g、大腿外罩 5.30 g、舵盘 0.70 g |
| `left/right_pushrod_link` | 0.000826 | -0.021119, 0.000000, -0.012422 | 副拉杆 0.83 g |
| `left/right_calf_link` | 0.033743 | 0.038668, ∓0.001473, -0.014655 | 2208 电机底座 23.80 g、小腿 6.43 g、膝销 1.18 g、编码器 0.83 g、轴承 0.92 g、D 枢轴肩螺钉 0.56 g |
| `left/right_wheel_link` | 0.021028 | -0.000050, ±0.001279, 0.000102 | 2208 电机转子 15.20 g、轮胎 5.83 g |

完整惯量张量（ixx, ixy, ixz, iyy, iyz, izz）见 `parameters.md` 或 URDF `<inertial>`。

> **说明**：电池按 22 g 假设（BOM 中 1100 mAh 锂电典型 20–25 g）；未计入舵机线缆、部分螺丝/胶水/热熔螺母等细小质量，实际整机质量可能比 0.322 kg 高 5–10%。若后续称重，只需按比例或逐 link 修改 `<mass>` 与 `<inertia>`。

---

## 5. 视觉与碰撞几何

**视觉（visual）**：每个 link 一个 OBJ，由该 link 下所有零件合并、按材质分组（`usemtl`），共用 `robot.mtl`。不降采样（未使用 `decimate`，避免轮胎网格超出原始包围盒导致穿地），仅通过 `MeshPart.meshFromShape(LinearDeflection, AngularDeflection)` 控制三角形数。

| link | 三角形数 | 视觉包围盒（零位, URDF 根坐标系, m） |
|---|---|---|
| `base_link` | 106 004 | (-0.0304, -0.0443, 0.0354) … (0.0292, 0.0443, 0.0796) |
| `left/right_thigh_link` | 11 132 / 11 142 | (-0.0517, ±0.0296, 0.0313) … (0.0158, ±0.0468, 0.0689) |
| `left/right_pushrod_link` | 476 | (-0.0629, ±0.0408, 0.0355) … (-0.0098, ±0.0428, 0.0771) |
| `left/right_calf_link` | 44 990 / 45 000 | (-0.0627, ±0.0226, 0.0047) … (0.0138, ±0.0476, 0.0453) |
| `left/right_wheel_link` | 7 752 | (-0.0185, ±0.0369, 0.0000) … (0.0185, ±0.0554, 0.0369) |
| 合计 | 234 724 | 整机 (-0.0629, -0.0554, 0.0000) … (0.0292, 0.0554, 0.0796) |

**碰撞（collision）**：全部简化为 URDF 原生基元（Isaac Sim / PhysX / MuJoCo 均原生支持，无需再生成凸包），保证物理仿真稳定与实时性：

| link | 基元 | 尺寸 | 说明 |
|---|---|---|---|
| `base_link` | box | 0.059675 × 0.064000 × 0.040257 | 包住机身主体，含前板、电池、电控 |
| `left/right_thigh_link` | box | 0.050 × 0.011 × 0.012 | 绕 Y 旋转 2.775618 rad 贴合大腿倾斜 |
| `left/right_pushrod_link` | box | 0.052 × 0.004 × 0.006 | 绕 Y 旋转 2.513931 rad |
| `left/right_calf_link` | box | 0.032 × 0.012 × 0.016 | 绕 Y 旋转 0.363429 rad |
| `left/right_wheel_link` | cylinder | r = 0.018500, length = 0.013000 | rpy = (π/2, 0, 0)，圆柱轴转到 Y 轴；半径与 STEP 轮胎外径一致（Ø37 mm，轮胎宽 10 mm + 电机转子外露） |

---

## 6. 在 Isaac Sim 中导入

1. 拷贝整个 `micro_wheeled_leg_robot/` 目录到本地（**不要只拷 .urdf**，网格用相对路径引用）。
2. Isaac Sim（4.x 及以上）：`File → Import...` 选择 `micro_wheeled_leg_robot.urdf`，或在 `isaac_sim` 中通过 URDF Importer 扩展导入。
3. 导入选项建议：
   - **Fix Base Link**：不勾选（轮足机器人 base 需浮动）；仅做运动学可视化/固定基座测试时再勾选。
   - **Collision From Visuals**：关闭（URDF 已带简化碰撞基元，避免用 23 万面 OBJ 做碰撞）。
   - **Parse Mimic Joints**：开启（新版 URDF Importer 会把 mimic 写成 NewtonMimicAPI / 物理约束；旧版本忽略 mimic 时，4 个 mimic 关节仍可作为独立关节存在，需在控制器中按上表系数联动，或直接把 `knee`、`pushrod` 驱动设为目标位置）。
   - **Joint Drive Type**：训练用 `position`（或 `velocity`），仅查看用 `none`。
   - **Self Collision**：关闭（相邻连杆在紧凑位姿下包围盒会接触）。
4. 导入后 `base_link` 应为根、`+Z` 朝上、轮底恰好在地面 `Z=0`。可先用 `play` 观察零位姿态：机身底面离地 39.4 mm，轮心高 18.5 mm。
5. 若使用 Isaac Lab：`UrdfFileCfg(asset_path=".../micro_wheeled_leg_robot.urdf", fix_base=False, ...)`，mimic 关节在 Isaac Lab 中默认按固定约束/驱动处理，建议设置 `joint_pos` 初始为 0。

### 6.1 驱动与动作空间建议

- 4 个独立自由度：`left_hip_joint`、`right_hip_joint`（位置控制，范围见上表）、`left_wheel_joint`、`right_wheel_joint`（速度控制，±50 rad/s）。
- 给定髋角 θ 时，期望的膝角 = `-2.145960·θ`，副拉杆角 = `0.949862·θ`，轮心高度可由解析式/`parameters.md` 中的几何计算；固件高度滑块 32–85 mm 中 **37.6–85 mm** 可由 URDF 限位覆盖（32–37.6 mm 对应髋角 > +1.0°，大腿/车轮与机身/小腿会干涉，已在 URDF 限位中截断，见 3.3 节）。
- 轮子驱动力矩 0.2 N·m、速度 50 rad/s 为按 2208 云台电机规格给的保守值，可训练中调整。

---

## 7. 验证结果

| 检查项 | 结果 |
|---|---|
| XML 合法性 / link 与 joint 唯一性 / 单根 / 全可达 / 无环 | 通过 |
| 惯量正定与三角不等式（9 个 link） | 通过 |
| mimic 目标始终落在关节限位内（全行程扫描） | 通过 |
| 相对网格路径存在、OBJ/MTL 可解析 | 通过 |
| 视觉网格零位包围盒 vs STEP 期望包围盒 | 一致（-0.0629,-0.0554,0 → 0.0292,0.0554,0.0796） |
| 零位轮底触地（z=0）、整机高度 79.6 mm | 通过 |
| 腿部可达高度范围（相对零位抬升 -1.8 … +50.6 mm，机身离地 37.6–90.0 mm） | 覆盖固件 37.6–85 mm（32–37.6 mm 因干涉截断，见 3.3） |
| 连杆干涉检查（真实网格全行程，新旧限位对照，见 3.3） | 新限位内 0 干涉、最小间隙 1.48 mm；旧限位大腿–车轮 −1.0 mm、机身–小腿 −1.4 mm |
| MuJoCo 4.2.0 `MjModel.from_xml_path` 加载 | 成功：`nq=8 nv=8 nbody=9 ngeom=9 njnt=8` |
| 合计 | **104 项检查，0 错误** |

---

## 8. RobotCAD 打开与运动学仿真

环境：**FreeCAD 26.3.0** + **RobotCAD 插件包 12.11.2**（`%APPDATA%/FreeCAD/v26-3/Mod/freecad.robotcad`，`package.xml` 版本 12.11.2；其 Python 模块 `freecad.cross.version.__version__` 自报 `1.0.1`，`simulation_report.json` 中 `robotcad_version` 即该模块值）。

### 8.1 用 RobotCAD 打开 URDF（`robotcad/`）

- 入口脚本 `work/rc_import.py`（以 FreeCAD GUI 宏方式运行）：激活 `CrossWorkbench` 后调用
  `freecad.cross.robot_from_urdf.robot_from_urdf_path(doc, urdf, remove_solid_splitter=True, create_without_solids=True)`，导入耗时约 5.5 s，生成 320 个文档对象并另存为 `robotcad/micro_wheeled_leg_robot.FCStd`。
- **兼容性补丁**：RobotCAD 12.11.2 在 `set_collision_appearance()` 中对 `App::Link` 的 `ViewProviderLink` 设置 `ShapeMaterial` 属性，而 FreeCAD 26.3 的 `Gui.ViewProviderLink` 无此属性（`AttributeError`）。脚本在调用前对该函数做了包装：捕获异常后仅隐藏碰撞外观容器，导入继续完成。直接在本机 FreeCAD 界面用 RobotCAD 自带导入命令导入同一个 URDF 也会遇到该问题，因此推荐直接打开已生成的 `FCStd`（在 FreeCAD 中打开后切到 **Cross** 工作台即可看到机器人、关节轴与可驱动属性）。
- 导入结果（`robotcad/robotcad_import_info.json`）：
  - 9 个 `Cross::Link`（`base_link`、`left/right_thigh_link`、`left/right_pushrod_link`、`left/right_calf_link`、`left/right_wheel_link`）与 8 个 `Cross::Joint`：`left/right_hip_joint`（revolute）、`left/right_knee_joint`（revolute，`Mimic=True`，`MimickedJoint=hip`，`Multiplier=-2.14596`）、`left/right_pushrod_joint`（revolute，`Mimic=True`，`MimickedJoint=hip`，`Multiplier=0.949862`）、`left/right_wheel_joint`（continuous）；另有 1 个 `Robot` 容器对象。
  - RobotCAD 会自动把关节轴规范到 Z 并补偿子连杆 `MountedPlacement`，零位各 link `Placement` 与 URDF 正运动学一致（位置误差 3.1e-14 mm、姿态误差 0°）。
  - 可驱动变量（`robot.Proxy.joint_variables`）：`left_hip_joint`→`left_hip_joint_deg`、`right_hip_joint`→`right_hip_joint_deg`、`left_wheel_joint`→`left_wheel_joint_deg`、`right_wheel_joint`→`right_wheel_joint_deg`；4 个 mimic 关节由 RobotCAD 在 `recompute()` 时按 `Position = Multiplier × 驱动关节 Position + Offset` 自动联动，无需单独驱动。
- 关键位姿静帧（`work/rc_keys.py`，每个位姿在全新 FreeCAD 会话中打开 `FCStd` 驱动并保存 1100×800 图）：
  `robotcad_zero_side.png` / `robotcad_zero_iso.png`、`robotcad_squat_side.png` / `robotcad_squat_iso.png`（hip +1.000°，机身离地 37.6 mm）、`robotcad_extend_side.png` / `robotcad_extend_iso.png`（hip -35.156°，离地 90.0 mm）。侧视图中橙色为左大腿、黄绿色为左副拉杆、红色为左小腿、黑色为车轮；机身为灰色（等轴图中右腿为紫色大腿 + 蓝色小腿）。

> 说明：初版 URDF 把小腿 D 枢轴处的 2 颗 M2 肩螺钉（`screw_m2_a/c`，0.557 g/颗）归到了 `base_link`，导致伸展位姿下螺钉留在原地呈"悬空"状。现已将其改归 `left/right_calf_link`（与同处的 `bearing3_D_*`、`column_3mm_D_*` 一致），总质量不变（0.321807 kg），各连杆质量/质心/惯量与网格归属随之更新（见第 4、5 节与 `parameters.md`）。

### 8.2 运动学仿真（`sim/`）

`work/rc_sim.py` 打开 `FCStd`，通过 `robot.Proxy.set_joint_values({CrossJoint: 弧度})` 写入 hip/wheel 指令并 `doc.recompute()` 更新全部 link 的 `Placement`（mimic 关节自动联动），逐帧读取 FreeCAD 视口并做独立 URDF 正运动学校核。

| 项目 | 设置 / 结果 |
|---|---|
| 轨迹 | 4.5 s，91 帧（20 fps）；hip 分段 smoothstep 路点：0 s→0°，1.5 s→+1.000°（新下蹲极限），3.0 s→-35.156°（伸展极限），4.5 s→0° |
| 车轮 | `left/right_wheel_joint` 连续转动 ω = 1.5 rad/s（4.5 s 累计 386.6°） |
| 驱动方式 | 位置运动学（`set_joint_values` + `recompute`），非物理动力学；每帧重算约 0.26 s |
| 髋角实测 | -35.1562° … +1.0000°（全行程到新限位） |
| 膝角实测（mimic） | -2.146° … +75.444°，膝/髋比均值 **-2.145960** |
| 副拉杆实测（mimic） | -33.394° … +0.950°，副拉杆/髋比均值 **0.949862** |
| 机身离地间隙 | 零位 39.41 mm；下蹲最大（t=1.5 s）**37.62 mm**；伸展最大（t=3.0 s）**90.02 mm**（固件 37.6–85 mm 落在该区间内；旧限位 29.52 mm 已因干涉截断） |
| 轮轴位置（base 系） | z：-32.11 … +20.29 mm；x：-2.97 … +0.03 mm（腿部伸缩带来的少量前后位移） |
| RobotCAD vs URDF FK 校核 | 零位 3.1e-14 mm / 0°；全 91 帧最大 7.54e-14 mm / 1.2e-6° |
| 限位与有限性 | 所有关节始终在 URDF 限位内；`all_frames_finite=true` |

仿真产物：
- `sim/simulation_report.json`：统计摘要（含 FreeCAD/RobotCAD 版本、路点、实测范围）；
- `sim/sim_trajectory.csv`：91 帧逐帧数据（指令/实测关节角、轮轴与关键连杆位置、左右与平均离地间隙、FK 误差）；
- `sim/frames/frame_000…090.png`（640×480）与 `sim/robotcad_sim.gif`（动画）；
- `sim/sim_joint_angles.png`（关节角曲线 + 限位虚线）、`sim/sim_height_workspace.png`（离地间隙曲线 + 固件 32–85 mm 区间 + 轮轴 x/z）、`sim/sim_contact_sheet.png`（6 个关键时刻拼图）。

复现命令见第 10 节。

### 8.3 在 FreeCAD 界面中手动操作（导入检查 / 驱动）

**打开与检查（推荐：直接开 `FCStd`）**

1. 启动 FreeCAD 26.3 → `File → Open`（Ctrl+O）打开 `robotcad/micro_wheeled_leg_robot.FCStd`。
2. 顶部工作台下拉框切到 **RobotCAD - ROS2**（此时才会出现 RobotCAD 工具栏与"RobotCAD"菜单）。
3. Model 树：`micro_wheeled_leg_robot`（Robot 容器）下挂 9 个 `*_link` 与 8 个 `*_joint`；另一个顶层组 `URDF Parts` 内有 `Visuals / Reals / Collisions / Solids_and_meshes` 子组，放各 link 的网格/碰撞基元。
4. 检查要点（选中对象看属性编辑器 **Data** 页）：
   - Joint：`Type`、`Parent`/`Child`、`LowerLimit`/`UpperLimit`（**度**）、`Mimic`、`Multiplier`、`MimickedJoint`；`Position` 只读（rad）。预期值：`hip` revolute base→thigh `-35.156…1.000`；`pushrod` revolute base→pushrod `-37.471…4.011`，`Mimic=True` ×0.949862 → hip；`knee` revolute thigh→calf `-5.500…78.495`，`Mimic=True` ×-2.14596 → hip；`wheel` continuous calf→wheel；右侧数值相同。
   - Link：`Mass`（base 0.192046、thigh 0.009283、pushrod 0.000826、calf 0.033743、wheel 0.021028 kg）、`CenterOfMass`、`Ixx…Izz`、`Visual/Real/Collision`。
   - 视图：工具栏放大镜 `Fit all`；选中对象按空格显隐；RobotCAD 工具栏 `Manage link display` 可切换 Visual/Real/Collision。

**从 URDF 在界面里重新导入的注意点**

- 工具栏按钮 `Import a URDF or xacro file` 调用 `robot_from_urdf_path(doc, urdf, remove_solid_splitter=True)`，默认 `create_without_solids=False`：会把每个 visual 网格转成实体；本模型 `base_link`（10.6 万面）在实测中报 `Can't create solid for mesh. Skip creating solid. Not enough memory available` / `Error when importing geometry for base_link` 并长时间无响应。**不要用该按钮导入本 URDF。**
- 正确做法：`View → Panels → Python console`，先 `File → New`，执行：
  ```python
  from freecad.cross.robot_from_urdf import robot_from_urdf_path
  robot = robot_from_urdf_path(App.ActiveDocument, r".../micro_wheeled_leg_robot.urdf", remove_solid_splitter=True, create_without_solids=True)
  App.ActiveDocument.recompute()
  Gui.SendMsgToActiveView("ViewFit")
  ```
  约 5.5 s 得到与 `FCStd` 相同的 320 个对象（也可运行 `work/rc_import.py` 宏）。
- 本机安装目录 `freecadgui_utils.py` 已含 `ShapeMaterial` 保护（`if not hasattr(boundObjGui, 'ShapeMaterial'): return boundObj`，备份 `.bak_20261226`）；若重装/升级 RobotCAD 后导入报 `AttributeError: 'Gui.ViewProviderLink' object has no attribute 'ShapeMaterial'`，需重新打此补丁或改用上面的 `FCStd` / 控制台方式。

**让机器人动起来（两种点选方式 + 一段动画宏）**

- 只有 4 个可独立驱动量：`left_hip_joint_deg`、`right_hip_joint_deg`（度，-35.156…+1.000）、`left_wheel_joint_deg`、`right_wheel_joint_deg`（度，连续）；`knee`/`pushrod` 为 mimic，由 RobotCAD 自动联动，无需也不能单独驱动。
- 方式 A（属性面板）：Model 树选中最顶层 `micro_wheeled_leg_robot`（Robot 本身）→ Data 页 → `JointValues` 组 → 双击改角度回车，机器人即摆到对应位姿（例如两 hip 填 `1.0` 下蹲、`-35` 伸展、`0` 回零；越界值会被自动钳到限位，填 `5.4` 会被钳到 `1.0`）。
- 方式 B（Set Joints 对话框）：先选中 Robot 对象 → RobotCAD 工具栏 `Set Joints`（键盘序列 `S`、`J`）→ 弹窗 `Set Joint Values` 的 Manual Input 表格中逐行改值（单位 deg），或在下方 `Joint values` 输入框按表格顺序输入（如 `1.0 0 1.0 0`）→ 点 OK 生效。
- 方式 C（连续动画宏，已备好 `work/rc_demo_play.py`）：在 Python console 执行
  `exec(open(r"C:/Users/Administrator/WorkBuddy/2026-12-26-17-25-42/work/rc_demo_play.py", encoding="utf-8").read())`
  约 9 s 内完成 髋 0°→+1.00°（下蹲）→-35.16°（伸展）→0° 并配合两轮 1.5 rad/s 连续滚动，结束回零；可改脚本顶部 `WAYPOINTS` / `WHEEL_OMEGA` / `TOTAL`。
- 注意：工具栏的 `Rotate joint/link by X/Y/Z axis` 是建模用（把关节原点永久旋转 45°），不是驱动，误点请 Ctrl+Z 撤销。

---

## 9. 已知限制与假设

1. **四连杆以两个线性 mimic 近似**：膝角最大 2.04°、副拉杆 1.14°、轮心 1.78 mm 误差；不是严格闭链约束。
2. **质量/惯量是基于 CAD 体积与假设密度的估算**：电池 22 g 为假设；未计线缆、胶水、热熔螺母等；舵机与 2208 电机用规格书质量。绝对质量偏轻，但各连杆质量比与惯量分布合理。
3. **碰撞为简化基元**：包围盒略大于真实外形，紧贴障碍时可能提前接触（旧限位下碰撞基元未穿透但间隙仅 0.6–0.8 mm）；轮胎为完整圆柱（未做胎纹）。真实网格干涉以 `work/check_visual_interference.py` 为准。
4. **视觉网格未 decimate**：保留约 23.5 万三角形，外观与 STEP 一致；若需轻量化可在 Isaac Sim 中用 `Mesh Decimation` 或修改 `work/build_robot.py` 的 `(LinearDeflection, AngularDeflection)` 后重建。
5. **舵机/电机内部结构**：舵机按整机刚体（20.6 g）计入 `base_link`，2208 电机拆为底座（小腿）+ 转子（车轮），未建模内部轴承/磁钢细节。
6. **固件参数与 URDF 限位的差异**：速度、effort 取自 `3.Software/wl_pro_robot` 的当前代码；髋下限位沿用固件的 -35.156°（tick 2510），但**上限位由固件 +5.449°（tick 2110）收紧为 +1.000°**——固件允许的最大下蹲角下大腿与车轮、机身与小腿会穿透 1.0–1.5 mm（见 3.3）。若真机固件仍下发到 +5.449°，需在控制器里把髋指令钳到 ≤ +1.0°（对应机身离地 ≥ 37.6 mm）；若更换舵机/四连杆几何需重新做干涉检查并更新限位。
7. **RobotCAD 运动学仿真为位置级（非动力学）**：`set_joint_values` + `recompute` 只验证运动学/几何（位姿、限位、mimic 联动、足端/机身高度），不含接触力、惯量响应与闭环约束；四条连杆仍以线性 mimic 近似（误差见 3.2）。
8. **RobotCAD 12.11.2 与 FreeCAD 26.3 的 API 差异**：URDF 导入时 `set_collision_appearance` 设置 `ShapeMaterial` 会抛 `AttributeError`，需使用 `work/rc_import.py` 中的包装（或直接用已生成的 `FCStd`）；该补丁只影响碰撞外观着色，不影响几何、质量或运动学。

---

## 10. 重建与二次修改

生成、校验、导入与仿真脚本位于工作区 `work/`：

| 脚本 | 作用 |
|---|---|
| `build_robot.py` | 读取 STEP → 聚合质量/惯量 → 网格化并写 OBJ/MTL → 写 URDF 与 `build_report.json` |
| `validate_urdf.py` | 104 项结构/惯量/路径/包围盒/MuJoCo 加载校验，输出 `validation_report.json` |
| `gen_docs.py` | 由 URDF + `build_report.json` 生成 `docs/parameters.md` |
| `render_preview.py` / `render_pose.py` / `draw_kinematics.py` | 渲染 `docs/` 下预览图与运动学示意图 |
| `rc_import.py` | （FreeCAD GUI 宏）RobotCAD 打开 URDF、保存 `robotcad/*.FCStd` 与导入清单/零位图 |
| `rc_sim.py` | （FreeCAD GUI 宏）RobotCAD 运动学仿真：91 帧、GIF、CSV、报告与分析图 |
| `rc_keys.py` | （FreeCAD GUI 宏，`RC_TAG=zero|squat|extend`、`RC_KIND=side|iso`）渲染关键位姿静帧 |
| `check_interference.py` | URDF 碰撞基元（box/cylinder）全行程两两干涉扫描（FreeCAD Part 布尔/距离），输出 `interference_report.json` |
| `clearance_curve.py` | 碰撞基元间隙-髋角曲线，输出 `clearance_curves.json` |
| `check_visual_interference.py` | 真实 CAD 网格（`meshes/visual/*.obj`）逐角度干涉扫描与最小间隙，输出 `visual_interference_report.json` |
| `limits_margin.py` / `plot_clearance.py` | 新旧限位对照、真实四连杆复核、mimic 关节余量 → `limits_margin_report.json` / `docs/interference_clearance.png` |

运行方式：

```bash
# 1) 无头重建 URDF/网格/文档并校验（FreeCAD 自带 Python / freecadcmd）
"C:/Program Files/FreeCAD 26.3/bin/freecadcmd.exe" work/build_robot.py
"C:/Program Files/FreeCAD 26.3/bin/freecadcmd.exe" work/validate_urdf.py
"C:/Program Files/FreeCAD 26.3/bin/python.exe"  work/gen_docs.py
# 1b) 干涉/间隙复核（碰撞基元 + 真实网格）
"C:/Program Files/FreeCAD 26.3/bin/freecadcmd.exe" work/check_interference.py
"C:/Program Files/FreeCAD 26.3/bin/python.exe"  work/check_visual_interference.py
"C:/Program Files/FreeCAD 26.3/bin/python.exe"  work/limits_margin.py
"C:/Program Files/FreeCAD 26.3/bin/python.exe"  work/plot_clearance.py

# 2) RobotCAD 导入 + 仿真 + 关键位姿渲染（需要 FreeCAD GUI）
"C:/Program Files/FreeCAD 26.3/bin/freecad.exe" work/rc_import.py
"C:/Program Files/FreeCAD 26.3/bin/freecad.exe" work/rc_sim.py
RC_TAG=extend RC_KIND=iso "C:/Program Files/FreeCAD 26.3/bin/freecad.exe" work/rc_keys.py
```

修改 `PARTS` 中的质量模式/密度、`COLLISION` 尺寸或 `joint_limits` 后重新运行 1)+2) 即可；`build_report.json` 会记录每个零件的质量与三角形数。

---

## 11. 在线查看（viewer.robotsfan.com）

在线查看器 <https://viewer.robotsfan.com/> 完全在浏览器本地解析文件：它**无法访问本机磁盘上的相对路径**，也不会去服务器拉取 `meshes/`，只在"本次拖入 / 选中的文件"里按相对路径与文件名查找 `<mesh filename="...">`。

因此：

- **只拖入单个 `.urdf`** → 9 个 link / 8 个 joint 能解析（关节面板、结构树都有），但 9 个 OBJ 网格全部找不到，视口里只剩网格地面和坐标轴，看不到三维模型；
- **不支持 zip 压缩包**，也不支持 `data:` URI 或远程 URL 作为网格路径（已实测均无法显示）。

正确用法（任选其一，均已实测通过）：

1. **拖整个文件夹**：把 `micro_wheeled_leg_robot/` 文件夹（或上一级 `urdf/` 文件夹）整体拖到页面上，文件树中出现 `meshes/visual/*.obj` 后模型即显示；
2. **多选文件**：点「加载文件」，同时选中 `.urdf` 与 `meshes/visual/` 下 9 个 `.obj`（可一并选上 `robot.mtl`），查看器会按文件名匹配网格。

补充说明：查看器不解析 `robot.mtl`，OBJ 中按 `usemtl` 分组的零件会统一显示为白色，但不影响几何、关节联动、碰撞/惯量/质心显示；`micro_wheeled_leg_robot.urdf` 与 `micro_wheeled_leg_robot_isaac.urdf` 两种拖入方式均可正常显示。
