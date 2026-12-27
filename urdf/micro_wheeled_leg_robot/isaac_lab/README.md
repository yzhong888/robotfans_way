# Isaac Sim 5.1.0 强化学习流程（micro wheeled-leg robot）

本目录是给 **Isaac Sim 5.1.0** 用的完整 RL 流水线：导入 → 冒烟验证 → PPO 训练 → 回放。
上一版 `import_isaac.py` 是按 Isaac Sim 6.x 的 `URDFImporter / URDFImporterConfig` 写的，5.1.0 里没有这套 API，已全部改写为 5.1 的 legacy 命令式 API。

---

## 0. 版本矩阵（必须对齐）

| 组件 | 版本 | 说明 |
|---|---|---|
| Isaac Sim | **5.1.0** | Kit 107.3.3，Python 3.11 |
| Isaac Lab | **2.3.1**（2.3.0 亦可） | 官方 Release Notes：2.3.0 "built on Isaac Sim 5.1"；2.3.1 修了 5.1 URDF importer 的 `merge joints` 回归 |
| rsl-rl-lib | **>= 3.0.1** | Isaac Lab 2.3 的 `train.py` 强制检查此版本 |
| URDF importer | `isaacsim.asset.importer.urdf`（随 Isaac Sim 5.1 自带） | 5.1 只有 `URDFCreateImportConfig` + `URDFParseAndImportFile`；`URDFImporterConfig` 是 **6.0** 才引入的 |

Isaac Lab 2.3 安装方式（二选一）：

```bat
:: A. pip 方式（会自带 Isaac Sim 5.1.0）
pip install "isaaclab[isaacsim,all]==2.3.1"

:: B. 源码方式（本机已装 Isaac Sim 5.1.0，指向它）
git clone -b v2.3.1 https://github.com/isaac-sim/IsaacLab.git
cd IsaacLab && .\isaaclab.bat --install
```

下文统一用 `isaaclab.bat`（Linux 用 `./isaaclab.sh`）启动，它会把 Isaac Sim 的 python 环境带起来。

---

## 1. 文件清单

| 文件 | 作用 |
|---|---|
| `../micro_wheeled_leg_robot_rl.urdf` | RL 专用 URDF：在 `_isaac.urdf` 基础上**删掉 4 个 `<mimic>` 标签**，其余（几何/惯量/限位/阻尼）一字未改 |
| `../import_isaac.py` | 5.1.0 版导入脚本：URDF → `micro_wheeled_leg_robot_rl.usd`，并逐关节/逐碰撞体写入驱动增益、接触偏移、求解器迭代 |
| `../verify_isaac_51.py` | 5.1.0 头less 冒烟测试（纯 Isaac Sim，不需要 Isaac Lab）：验证 8 个 DOF、髋/膝/副拉杆/轮驱动跟踪、四连杆比例、落地不炸 |
| `robot_cfg.py` | `ArticulationCfg`：USD 路径、刚体/关节属性、4 组 `ImplicitActuatorCfg`（hip / knee / pushrod / wheel） |
| `micro_wheeled_leg_env.py` | `DirectRLEnv` 环境（观测 27 维、动作 4 维、奖励、终止、重置）+ `gym.register("MicroWheeledLeg-v0")` |
| `agent_cfg.py` | PPO 超参（rsl_rl） |
| `train.py` | 训练入口（独立脚本，不依赖 hydra/task registry） |
| `play.py` | 加载 checkpoint 回放 / 录视频 |

---

## 2. 三步跑起来

```text
（在 Isaac Sim 5.1.0 里）
   ①  Script Editor 里 Run ../import_isaac.py      → 生成 ../micro_wheeled_leg_robot_rl.usd
       或命令行： <isaac_sim>\python.bat <path>\import_isaac.py

   ②  命令行： <isaac_sim>\python.bat <path>\verify_isaac_51.py
       期望最后一行： SMOKE TEST: 13/13 passed

   ③  在 Isaac Lab 环境里：
       isaaclab.bat -p train.py --num_envs 4096 --max_iterations 1500 --headless
       先做 0 迭代冒烟： isaaclab.bat -p train.py --num_envs 16 --max_iterations 0
       训练完后：       isaaclab.bat -p play.py --checkpoint logs\rsl_rl\micro_wheeled_leg\<run>\exported\policy.pt --num_envs 4 --video
```

第 ① 步的输出（`SUMMARY` 段）应当是：

```
joints / drive : 8 / 8
colliders      : 8        (base 1 + 每腿 thigh/pushrod/calf/wheel 各 1)
rigid bodies   : 9
articulation   : 1
```

---

## 3. 导入脚本做了什么（以及为什么）

**导入配置（5.1.0 的 `ImportConfig` 字段名）**

| 选项 | 值 | 原因 |
|---|---|---|
| `fix_base` | `False` | 两轮自平衡，必须浮动基座 |
| `merge_fixed_joints` | `False` | URDF 里本来就没有 fixed 关节 |
| `collision_from_visuals` | `False` | URDF 自带 box / cylinder 碰撞体；勾了会用 23 万面 OBJ 建碰撞 |
| `convex_decomp` | `False` | 没有 mesh 碰撞体，无需分解 |
| `self_collision` | `False` | 零位相邻连杆碰撞体互相穿透 2.15~5.73 mm（大腿/小腿 5.73、小腿/轮 4.52、机身/大腿 2.15） |
| `parse_mimic` | `False` | RL URDF 已无 mimic；否则会生成 PhysX Tendon，在几千个克隆环境里不可靠 |
| `replace_cylinders_with_capsules` | `False` | 轮子必须保持圆柱（r=18.5 mm） |
| `make_default_prim` | `True` | 生成的 USD 可直接被 `UsdFileCfg` 引用 |
| `create_physics_scene` | `False` | `SimulationCfg` 会自己建 `/physicsScene` |

**导入后直接改 USD 的物理参数**（导入器 GUI 做不到逐关节）

| 关节 | Stiffness | Damping | maxForce | 依据 |
|---|---|---|---|---|
| `left/right_hip_joint` | 0.32 | 0.0107 | 0.4413 | 反射惯量 8.93e-5，ωn=60 rad/s，ζ=1；扭矩上限=RDS3032 规格 |
| `left/right_knee_joint` | 0.45 | 0.0151 | 0.5 | 反射惯量 1.26e-4（小腿+轮） |
| `left/right_pushrod_joint` | 0.06 | 0.0010 | 0.1 | 反射惯量 4.2e-6（质量已从 0.826 g 补到 2 g），ωn=120 |
| `left/right_wheel_joint` | 0.0 | 0.010 | 0.2 | 速度驱动；滚动时等效惯量 ≈1.1e-4，τ≈11 ms |

其余：`physxCollision:contactOffset=0.0005`、`restOffset=0`、`physxRigidBody:maxDepenetrationVelocity=0.1`、
`physxArticulation:solverPositionIterationCount=12`、`solverVelocityIterationCount=2`、`enabledSelfCollisions=False`。

---

## 4. 环境设计

### 4.1 四连杆的处理（关键）

URDF 的 `<mimic>`：`knee = -2.145960 * hip`、`pushrod = 0.949862 * hip`。
RL 版 URDF **删掉了 mimic**，改在 `_apply_action()` 里每个物理步写派生目标：

```python
hip_target     = f(action[0:2])           # 非对称映射，见下
knee_target    = -2.145960 * hip_target
pushrod_target =  0.949862 * hip_target
wheel_target   = 12.0 * action[2:4]       # rad/s
```

这样做的理由：PhysX mimic（`PhysxMimicJointAPI` / Tendon）是求解器约束，Isaac Lab 里克隆 4096 个环境时 `PhysxMimicJointAPI` 的复制有已知问题；而 PD 目标跟随与原四连杆真解的偏差在全髋关节行程内 ≤ 1.25 mm（D 销）、≤ 2.04°（膝角），对 RL 完全够用。四条驱动参数保持不变，所以即使你不删 `<mimic>` 直接 `parse_mimic=True` 也不会冲突，但不推荐（会多一套求解器约束）。

### 4.2 动作（4 维，[-1, 1]）

- `a[0..1]` → 左/右**髋关节位置目标**。髋限位是 `[-0.613592, +0.017453]`（不对称，0 rad 是自然站姿），所以 `a=0 → 0 rad`，正向 `+1 → +0.0174`，负向 `-1 → -0.610`。
- `a[2..3]` → 左/右**轮速度目标** `±12 rad/s`（轮半径 18.5 mm → ±0.22 m/s）。

### 4.3 观测（27 维）

`投影重力(3) | 机体系角速度(3) | 机体系线速度(3) | 腿部关节角(6：髋/膝/副拉杆) | 腿部关节角速度(6) | 轮速(2) | 上一步动作(4)`

### 4.4 奖励 / 终止

| 项 | 值 |
|---|---|
| alive | `+1.0` |
| 直立 | `+0.5·exp(-4·(g_x²+g_y²))` |
| 速度跟踪（机体系 x） | `+1.0·exp(-3·(v_x - v_cmd)²)`，`v_cmd ~ U(-0.3, 0.3) m/s` 每回合重采样 |
| 髋偏离 0 | `-0.05·Σhip²` |
| 横滚/俯仰角速度 | `-0.02·Σω_xy²`，偏航 `-0.05·ω_z²` |
| 动作变化率 | `-0.01·Σ(Δa)²` |
| 终止 | `-5.0` |
| 终止条件 | 倾角 > 0.8 rad（`g_z > -cos 0.8`）或偏离出生点 > 0.8 m；超时 20 s |

### 4.5 物理设置

`dt = 1/200 s`，`decimation = 4` → 策略 50 Hz；TGS，位置/速度迭代 8/2；`bounce_threshold_velocity=0.05`、`friction_offset_threshold=0.002`、`friction_correlation_distance=0.002`（默认 0.5 / 0.04 / 0.025 对 18.5 mm 的轮子都太大）。

地面：**不用 `spawn_ground_plane`**（plane 的默认接触偏移是 20 mm，比轮半径还大，并且它引用 Nucleus 资产）。改用一块 0.5 mm 接触偏移的大立方体，尺寸按 `num_envs × env_spacing` 自动算，覆盖所有环境。

### 4.6 几个数字（写代码时用到的）

- 整机质量 **0.324154 kg**，质心 **(x +3.7 mm, z +43.0 mm)**（x 向是前进方向），零位重力矩 0.0125 N·m（髋极限 0.4413 N·m，余量 35×）→ 静态很接近平衡，RL 容易学。
- 站姿：`hip = 0` 时 `base_link` 原点正好在地面（机身碰撞盒底 39.4 mm）；髋角越负机身抬得越高，`hip=-0.6136` 时 +50.6 mm。任何合法髋角下机身碰撞盒都不会碰地（最小离地 37.6 mm）。
- 非相邻碰撞体最小间隙 1.39 mm（大腿/副拉杆，hip=+1°），接触偏移 0.5 mm × 2 < 1.39 mm，不会产生幽灵接触。

---

## 5. 先用 verify 再上 RL

`verify_isaac_51.py` 是纯 Isaac Sim 5.1 脚本（`World` + `Articulation` 核心 API），不依赖 Isaac Lab：

- **Phase A（空中 0.25 s）**：命令 `hip=+0.05 rad`、`wheel=10 rad/s`，检查髋/膝/副拉杆跟踪（膝应为 -0.1073、副拉杆 +0.0475）以及轮速。
- **Phase B（落地 0.10 s）**：检查不飞、倾角 < 40°。
- **Phase C（落地 2.5 s、目标清零）**：允许倒下，但速度/高度必须有界（防去穿透弹飞）。

13 项全部 PASS 再进 RL；任何一项 FAIL 把输出贴给我即可定位。

---

## 6. 调参入口

| 现象 | 调哪里 |
|---|---|
| 训练初期一直立刻摔倒、reward 不涨 | `MicroWheeledLegEnvCfg.cmd_vx_range` 先改 `(0.0, 0.0)` 只学站；`rew_scale_track_vel=0` 再逐步放开 |
| 抖动 / 数值爆炸 | 先确认 `import_isaac.py` 跑过（接触偏移 0.5 mm 是写进 USD 的）；再把 `sim.dt` 降到 1/240 |
| 动作太硬 / 学不动 | `hip_action_neg_scale`（0.61 → 0.4）、`wheel_action_scale`（12 → 6）调小 |
| 想要真正的闭链 | `PhysxMimicJointAPI` 路线见上一版审查报告 C/W 节；或在 Isaac Sim 里用 Physics Joint 把副拉杆末端与小腿 D 销连起来 |
| 想换控制频率 | `decimation`（4→5 即 40 Hz）与 `sim.render_interval` 同步改 |

## 7. 常见问题

- **`ModuleNotFoundError: rsl_rl` / 版本过低**：`pip install rsl-rl-lib==3.0.1`（Isaac Lab 2.3 的硬性要求）。
- **`Not all actuators are configured! ...` 警告**：2.3 里 8 个关节都被 4 组 actuator 覆盖就不会出现；出现说明 USD 里关节名和 `robot_cfg.py` 不匹配（重新跑 `import_isaac.py`）。
- **`No joints found for actuator group`**：同上，或 `import_isaac.py` 没生成 USD 就启动了训练（`require_usd()` 会先报 `FileNotFoundError`）。
- **`The environment must be inherited from ... DirectRLEnv`**：`gym.register` 的 entry point 没被导入——从 `isaac_lab` 目录启动 `train.py`（脚本自己会把目录插进 `sys.path`）。
- **控制台出现 Mimic / tendon 报错**：说明用的是带 `<mimic>` 的旧 URDF，换 `micro_wheeled_leg_robot_rl.urdf`。
- **GUI 里看着全黑**：URDF 材质色本来就是 `rubber_black` / `carbon_black`（0.03~0.16），不影响物理；训练用 headless 即可。
