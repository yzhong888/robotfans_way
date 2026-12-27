# 参数总表 — micro_wheeled_leg_robot

本文件由 `work/gen_docs.py` 从 `micro_wheeled_leg_robot.urdf` 与 `work/build_report.json` 自动生成，数值与 URDF 一致。

## 1. 关节表

| 关节 | 类型 | 父 link | 子 link | origin xyz (m) | origin rpy | 轴 | lower (rad) | upper (rad) | effort (N·m) | velocity (rad/s) | damping | friction | mimic |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `left_hip_joint` | revolute | `base_link` | `left_thigh_link` | 0.001904 0.032100 0.054914 | 0 0 0 | `0 1 0` | -0.613592 | 0.017453 | 0.441300 | 11.635000 | 0.020000 | 0.005000 | — |
| `left_pushrod_joint` | revolute | `base_link` | `left_pushrod_link` | -0.015791 0.041800 0.071128 | 0 0 0 | `0 1 0` | -0.654000 | 0.070000 | 1.000000 | 11.635000 | 0.005000 | 0.001000 | `left_hip_joint` ×0.949862 |
| `left_knee_joint` | revolute | `left_thigh_link` | `left_calf_link` | -0.048638 0.006500 -0.018640 | 0 0 0 | `0 1 0` | -0.096000 | 1.370000 | 1.000000 | 11.635000 | 0.010000 | 0.002000 | `left_hip_joint` ×-2.145960 |
| `left_wheel_joint` | continuous | `left_calf_link` | `left_wheel_link` | 0.046734 0.005050 -0.017774 | 0 0 0 | `0 1 0` | — | — | 0.200000 | 50.000000 | 0.000500 | 0.000200 | — |
| `right_hip_joint` | revolute | `base_link` | `right_thigh_link` | 0.001904 -0.032100 0.054914 | 0 0 0 | `0 1 0` | -0.613592 | 0.017453 | 0.441300 | 11.635000 | 0.020000 | 0.005000 | — |
| `right_pushrod_joint` | revolute | `base_link` | `right_pushrod_link` | -0.015791 -0.041800 0.071128 | 0 0 0 | `0 1 0` | -0.654000 | 0.070000 | 1.000000 | 11.635000 | 0.005000 | 0.001000 | `right_hip_joint` ×0.949862 |
| `right_knee_joint` | revolute | `right_thigh_link` | `right_calf_link` | -0.048638 -0.006500 -0.018640 | 0 0 0 | `0 1 0` | -0.096000 | 1.370000 | 1.000000 | 11.635000 | 0.010000 | 0.002000 | `right_hip_joint` ×-2.145960 |
| `right_wheel_joint` | continuous | `right_calf_link` | `right_wheel_link` | 0.046734 -0.005050 -0.017774 | 0 0 0 | `0 1 0` | — | — | 0.200000 | 50.000000 | 0.000500 | 0.000200 | — |

角度换算与驱动自由度：

- `hip`: lower = -0.61359 rad = -35.15625°，upper = 0.01745 rad = 1.00000°
- `knee` mimic 系数 -2.145960 → 膝角范围 -0.0960 … 1.3700 rad（-5.50° … 78.50°）
- `pushrod` mimic 系数 0.949862 → 副拉杆角范围 -0.6540 … 0.0700 rad（-37.47° … 4.01°）
- 独立广义坐标：4 个（`left/right_hip_joint`、`left/right_wheel_joint`）；4 个 mimic 关节不增加自由度。

## 2. 连杆质量、质心与惯量

惯量以各 link 自身坐标系、质心处表示，单位 kg·m²。

| link | mass (kg) | com x (m) | com y (m) | com z (m) | ixx | ixy | ixz | iyy | iyz | izz |
|---|---|---|---|---|---|---|---|---|---|---|
| `base_link` | 0.192046 | 0.010862 | -0.000001 | 0.054631 | 7.705715e-05 | -3.684663e-09 | 2.544816e-06 | 6.566976e-05 | 2.474861e-09 | 1.181979e-04 |
| `left_thigh_link` | 0.009283 | -0.012099 | 0.006470 | -0.003029 | 7.477276e-07 | 2.904887e-08 | -7.151585e-07 | 3.259030e-06 | 1.097436e-08 | 2.896278e-06 |
| `left_pushrod_link` | 0.000826 | -0.021119 | 0.000000 | -0.012422 | 9.593426e-08 | -4.706853e-21 | -1.288725e-07 | 2.891599e-07 | -3.229761e-21 | 1.937761e-07 |
| `left_calf_link` | 0.033743 | 0.038668 | -0.001473 | -0.014655 | 3.424392e-06 | 5.715127e-07 | 3.406136e-06 | 1.241761e-05 | -2.249539e-07 | 1.103748e-05 |
| `left_wheel_link` | 0.021028 | -0.000050 | 0.001279 | 0.000102 | 2.259164e-06 | -2.272813e-10 | 2.257087e-10 | 3.568017e-06 | -8.967921e-11 | 2.262698e-06 |
| `right_thigh_link` | 0.009283 | -0.012099 | -0.006470 | -0.003029 | 7.477234e-07 | -2.904823e-08 | -7.151556e-07 | 3.259009e-06 | -1.097432e-08 | 2.896261e-06 |
| `right_pushrod_link` | 0.000826 | -0.021119 | 0.000000 | -0.012422 | 9.593426e-08 | -6.062692e-22 | -1.288725e-07 | 2.891599e-07 | -4.390859e-22 | 1.937761e-07 |
| `right_calf_link` | 0.033743 | 0.038667 | 0.001473 | -0.014656 | 3.422446e-06 | -5.715303e-07 | 3.403853e-06 | 1.241762e-05 | 2.249079e-07 | 1.103943e-05 |
| `right_wheel_link` | 0.021028 | -0.000106 | -0.001279 | -0.000043 | 2.260510e-06 | 1.096268e-10 | 1.731021e-09 | 3.568017e-06 | -2.183611e-10 | 2.261352e-06 |

总质量：**0.321807 kg**（321.81 g）。

## 3. 零件质量明细（57 个 STEP 实体/组件）

质量来源：`rho` = 体积 × 密度；`spec` = 指定质量（规格书/假设）；`assumed` = 假设值。

### `base_link` — 192.046 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `servo_left` | servo | 20.6000 | spec（STS3032 20.6 g/只） |
| `servo_right` | servo | 20.6000 | spec（STS3032 20.6 g/只） |
| `base_plate_carbon` | carbon | 6.4235 | rho 1550 kg/m³ |
| `front_plate_steel` | steel | 92.0101 | rho 7850 kg/m³ |
| `battery_1100mah` | battery | 22.0000 | assumed（22 g） |
| `side_plate_left` | carbon | 4.2247 | rho 1550 kg/m³ |
| `side_plate_right` | carbon | 4.2247 | rho 1550 kg/m³ |
| `column_2x35_a` | aluminum | 0.4374 | rho 2700 kg/m³ |
| `column_2x35_b` | aluminum | 0.4374 | rho 2700 kg/m³ |
| `spacer_B_left_inner` | aluminum | 0.1644 | rho 2700 kg/m³ |
| `screw_m2_b` | steel | 0.5573 | rho 7850 kg/m³ |
| `screw_m2_d` | steel | 0.5573 | rho 7850 kg/m³ |
| `motor_mount_alu` | aluminum | 4.8198 | rho 2700 kg/m³ |
| `spring_mount_left` | pa12 | 1.3131 | rho 1010 kg/m³ |
| `spring_mount_right` | pa12 | 1.3131 | rho 1010 kg/m³ |
| `spacer_B_left_outer` | aluminum | 0.1644 | rho 2700 kg/m³ |
| `servo_driver_top_cover` | pa12 | 1.6172 | rho 1010 kg/m³ |
| `spacer_inner_a` | aluminum | 0.1644 | rho 2700 kg/m³ |
| `spacer_inner_b` | aluminum | 0.1644 | rho 2700 kg/m³ |
| `spacer_inner_c` | aluminum | 0.1644 | rho 2700 kg/m³ |
| `spacer_top_left` | aluminum | 0.1644 | rho 2700 kg/m³ |
| `spacer_top_right` | aluminum | 0.1644 | rho 2700 kg/m³ |
| `column_3mm_B_left` | aluminum | 0.0318 | rho 2700 kg/m³ |
| `column_3mm_B_right` | aluminum | 0.0318 | rho 2700 kg/m³ |
| `esp32_controller_pcb` | pcb | 9.2505 | rho 1850 kg/m³ |
| `bearing3_B_left` | steel | 0.2232 | rho 7850 kg/m³ |
| `bearing3_B_right` | steel | 0.2232 | rho 7850 kg/m³ |

### `left_thigh_link` — 9.283 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `servo_horn_left` | pom | 0.7036 | rho 1410 kg/m³ |
| `thigh_left` | pa12 | 3.2808 | rho 1010 kg/m³ |
| `thigh_cover_left` | pa12 | 5.2991 | rho 1010 kg/m³ |

### `left_pushrod_link` — 0.826 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `pushrod_left` | pa12 | 0.8258 | rho 1010 kg/m³ |

### `left_calf_link` — 33.743 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `calf_left` | pa12 | 6.4270 | rho 1010 kg/m³ |
| `motor_base_left` | motor | 23.8000 | spec（2208 底座 23.8 g） |
| `as5600_encoder_left` | pcb | 0.8258 | rho 1850 kg/m³ |
| `bearing3_D_left` | steel | 0.2232 | rho 7850 kg/m³ |
| `bearing4_knee_left_inner` | steel | 0.3479 | rho 7850 kg/m³ |
| `bearing4_knee_left_outer` | steel | 0.3479 | rho 7850 kg/m³ |
| `knee_pin_left` | steel | 1.1828 | rho 7850 kg/m³ |
| `column_3mm_D_left` | aluminum | 0.0318 | rho 2700 kg/m³ |
| `screw_m2_a` | steel | 0.5573 | rho 7850 kg/m³ |

### `left_wheel_link` — 21.028 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `tire_left` | rubber | 5.8282 | rho 1150 kg/m³ |
| `motor_outrunner_left` | motor_rotor | 15.2000 | spec（2208 转子 15.2 g） |

### `right_thigh_link` — 9.283 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `servo_horn_right` | pom | 0.7036 | rho 1410 kg/m³ |
| `thigh_right` | pa12 | 3.2808 | rho 1010 kg/m³ |
| `thigh_cover_right` | pa12 | 5.2990 | rho 1010 kg/m³ |

### `right_pushrod_link` — 0.826 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `pushrod_right` | pa12 | 0.8258 | rho 1010 kg/m³ |

### `right_calf_link` — 33.743 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `calf_right` | pa12 | 6.4270 | rho 1010 kg/m³ |
| `motor_base_right` | motor | 23.8000 | spec（2208 底座 23.8 g） |
| `as5600_encoder_right` | pcb | 0.8258 | rho 1850 kg/m³ |
| `bearing3_D_right` | steel | 0.2232 | rho 7850 kg/m³ |
| `bearing4_knee_right_inner` | steel | 0.3479 | rho 7850 kg/m³ |
| `bearing4_knee_right_outer` | steel | 0.3479 | rho 7850 kg/m³ |
| `knee_pin_right` | steel | 1.1828 | rho 7850 kg/m³ |
| `column_3mm_D_right` | aluminum | 0.0318 | rho 2700 kg/m³ |
| `screw_m2_c` | steel | 0.5573 | rho 7850 kg/m³ |

### `right_wheel_link` — 21.028 g

| 零件 | 材质 | 质量 (g) | 质量来源 |
|---|---|---|---|
| `tire_right` | rubber | 5.8282 | rho 1150 kg/m³ |
| `motor_outrunner_right` | motor_rotor | 15.2000 | spec（2208 转子 15.2 g） |

## 4. 碰撞几何（URDF `<collision>` 基元）

| link | 基元 | origin xyz (m) | origin rpy (rad) | 尺寸 (m) |
|---|---|---|---|---|
| `base_link` | box | -0.000592 0.000000 0.059543 | 0.000000 0.000000 0.000000 | 0.059675 0.064000 0.040257 |
| `left_thigh_link` | box | -0.024319 0.003250 -0.009320 | 0.000000 2.775618 0.000000 | 0.050000 0.011000 0.012000 |
| `left_pushrod_link` | box | -0.021080 0.000000 -0.015294 | 0.000000 2.513931 0.000000 | 0.052000 0.004000 0.006000 |
| `left_calf_link` | box | 0.014955 0.002525 -0.005688 | 0.000000 0.363429 0.000000 | 0.032000 0.012000 0.016000 |
| `left_wheel_link` | cylinder | 0.000000 0.000000 0.000000 | 1.570796 0.000000 0.000000 | radius=0.018500 length=0.013000 |
| `right_thigh_link` | box | -0.024319 -0.003250 -0.009320 | 0.000000 2.775618 0.000000 | 0.050000 0.011000 0.012000 |
| `right_pushrod_link` | box | -0.021080 0.000000 -0.015294 | 0.000000 2.513931 0.000000 | 0.052000 0.004000 0.006000 |
| `right_calf_link` | box | 0.014955 -0.002525 -0.005688 | 0.000000 0.363429 0.000000 | 0.032000 0.012000 0.016000 |
| `right_wheel_link` | cylinder | 0.000000 0.000000 0.000000 | 1.570796 0.000000 0.000000 | radius=0.018500 length=0.013000 |

## 5. 视觉网格

| link | 文件 | 三角形数 | 文件大小 (KB) |
|---|---|---|---|
| `base_link` | `meshes/visual/base_link.obj` | 106,004 | 3545.5 |
| `left_thigh_link` | `meshes/visual/left_thigh_link.obj` | 11,132 | 343.1 |
| `left_pushrod_link` | `meshes/visual/left_pushrod_link.obj` | 476 | 13.2 |
| `left_calf_link` | `meshes/visual/left_calf_link.obj` | 44,990 | 1470.5 |
| `left_wheel_link` | `meshes/visual/left_wheel_link.obj` | 7,752 | 235.5 |
| `right_thigh_link` | `meshes/visual/right_thigh_link.obj` | 11,142 | 348.2 |
| `right_pushrod_link` | `meshes/visual/right_pushrod_link.obj` | 476 | 13.2 |
| `right_calf_link` | `meshes/visual/right_calf_link.obj` | 45,000 | 1471.9 |
| `right_wheel_link` | `meshes/visual/right_wheel_link.obj` | 7,752 | 237.5 |

材质库 `meshes/visual/robot.mtl`：carbon、pa12、pom、steel、aluminum、rubber、pcb、battery、servo、motor、motor_rotor，共 11 种。

## 6. 零位下各 link 原点（URDF 世界系，m）

| link | x | y | z | 说明 |
|---|---|---|---|---|
| `base_link` | 0.000000 | 0.000000 | 0.000000 | 根坐标系，机身参考原点 |
| `left_thigh_link` | 0.001904 | 0.032100 | 0.054914 | 髋关节（舵机输出轴） |
| `left_pushrod_link` | -0.015791 | 0.041800 | 0.071128 | 机身副拉杆枢轴 B |
| `right_thigh_link` | 0.001904 | -0.032100 | 0.054914 | 髋关节（舵机输出轴） |
| `right_pushrod_link` | -0.015791 | -0.041800 | 0.071128 | 机身副拉杆枢轴 B |
| `left_calf_link` | -0.046734 | 0.038600 | 0.036274 | 膝关节 C |
| `right_calf_link` | -0.046734 | -0.038600 | 0.036274 | 膝关节 C |
| `left_wheel_link` | -0.000000 | 0.043650 | 0.018500 | 轮轴中心 E，高度 = 轮半径 |
| `right_wheel_link` | -0.000000 | -0.043650 | 0.018500 | 轮轴中心 E，高度 = 轮半径 |

