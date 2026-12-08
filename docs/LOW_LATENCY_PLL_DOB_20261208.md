# 2026-12-08 低延迟电流直通、25 Hz 测速、2808 轮毂 DOB 与 1 kHz 错峰合帧更新说明

本次更新面向 `2808`（轮毂）与 `4015`（髋关节）双电机固件，重点解决轮腿机器人原地驻停和动态平衡中的**驱动器端延迟**、**低速静摩擦/齿槽死区**以及 **H7 500 Hz 合帧指令 / 1 kHz 错峰反馈协议同步**问题，同时保持原有 9 项 CAN 参数协议及 STM32F103C8T6 2 kHz 电流环 ISR 时序边界不变。

## 1. 改动内容

### 1.1 `IQ_SLEW` 支持 `0.0 A/s` 无斜坡直通，范围放宽至 `0.0 ~ 500.0 A/s`
- **旧问题**：参数 #5 `IQ_SLEW` 范围固定为 `0.01 ~ 10.0 A/s`（默认 `1.0 A/s`），且 `foc.c` 无 `0.0f` 直通逻辑。上位机或主控写入 `0.0f`（关闭斜坡）或 `30.0f` 时会被参数校验直接拒绝。
- **本次修改**：
  - `config/parameters.json` 及生成文件（`software/Config/parameter_catalog.def`、`examples/parameter_catalog.py`）：范围调整为 `0.0 ~ 500.0 A/s`（默认值保持 `1.0 A/s` 以兼容既有上电行为）。
  - `software/Control/Src/foc.c`：`config_valid()` 允许 `iq_slew_a_per_s >= 0.0f`；`Foc_Step()` 在 `iq_slew_a_per_s == 0.0f` 时直接令 `iq_reference_a = target_iq_a`，实现无斜坡直通。

### 1.2 速度低通由 8 Hz (20 ms) 提速至 25 Hz (6.37 ms)，并保留可选 PLL（2808 / 4015 通用）
- **旧问题**：`poll_encoder()` 采用 `MOTOR_SPEED_FILTER_TAU_S = 0.02f`（约 8 Hz，20 ms 群延迟），给 CAN 回传转速及电角度外推引入显著滞后。
- **本次修改**：
  - `software/Config/motor_setup.h` + `software/App/Src/app.c`：
    - 默认采用 **25 Hz 一阶低通**（`MOTOR_SPEED_FILTER_TAU_S = 0.0063662f`，`MOTOR_SPEED_USE_PLL = 0`）：低频群延迟 `6.37 ms`（含 1 kHz 差分 0.5 ms 共 ~`6.87 ms`），比二阶临界阻尼 PLL（`200 rad/s` 时双极点群延迟 `2/200 = 10.0 ms`）更低且无超调，同时将 AS5600 1-LSB 量化台阶压制至 ~`0.21 rad/s`。
    - 保留二阶临界阻尼 PLL 选项（编译加 `-DMOTOR_SPEED_USE_PLL=1`，默认 `MOTOR_SPEED_PLL_BW_RAD_S = 314.0f`，等效群延迟 `2/314 = 6.37 ms`）便于台架对照。

### 1.3 `2808` 轮毂端 1 kHz 局部动量扰动观测器（DOB）
- **背景**：轮毂电机存在静摩擦与齿槽转矩；若完全依赖上位机 200 Hz LQR 跨 CAN 补偿，环路延迟会限制补偿带宽。
- **本次修改**：
  - `software/Config/motor_setup.h`：
    - `MOTOR_MODEL == MOTOR_MODEL_2808` 默认启用 `MOTOR_WHEEL_DOB_ENABLE = 1`；
    - `MOTOR_MODEL == MOTOR_MODEL_4015` 默认 `MOTOR_WHEEL_DOB_ENABLE = 0`（髋关节承受腿部重力与地面反力，不适用自由轮惯量 DOB）。
    - 默认参数：`MOTOR_WHEEL_DOB_BW_RAD_S = 40.0f`，`MOTOR_WHEEL_DOB_INERTIA_A_S2_RAD = 0.0133f`，`MOTOR_WHEEL_DOB_LIMIT_A = 0.18f`，`MOTOR_WHEEL_DOB_GAIN = 0.85f`。
  - `software/App/Src/app.c`：在 1 kHz 前台 `poll_encoder()` 中按隐式一阶 Q 滤波器计算 `d_hat`（带抗饱和限幅），仅在 `FOC_MODE_CURRENT` 生效，停机/故障/切换模式自动清零，**0 µs 额外 ISR 开销**。如需纯电流台架对照，编译时可加 `-DMOTOR_WHEEL_DOB_ENABLE=0`。

### 1.4 500 Hz 合帧电流指令（`0x090`/`0x091`）与 1 kHz 错峰紧凑反馈（`0x740+ID`）
- **背景**：与 H7 主控 `MOTOR_FOC_GROUP_CURRENT = 1` 协议对齐（[group_current_wire.h](../../mylegwheel/App/Services/Inc/group_current_wire.h)）。
- **本次修改**：
  - `software/Config/can_config.h`：默认 `CAN_GROUP_CURRENT_ENABLE = 1u`、`CAN_COMPACT_FAST_PERIOD_US = 1000u`（可加 `-DCAN_GROUP_CURRENT_ENABLE=0` 切回旧版 200 Hz `0x700+ID`，供 PC 端 `desktop/` 调试台架查看旧高速帧）。
  - `software/BSP/Src/board_can.c`：启用 bxCAN Filter Bank 1 接收本组合帧 ID（`0x090` 对应 ID 1/2/3，`0x091` 对应 ID 5/6/7）及 ID 1 错峰锚点 `0x741`。
  - `software/Communication/Src/can_protocol.c`：
    - 1 kHz 紧凑帧 `0x740+ID`（DLC = 7）：12-bit 原始 AS5600 编码器角 + 15-bit 转速（`0.02 rad/s`，无效发 `-16384` 哨兵）+ 13-bit 实测 `Iq`（`1 mA`）+ `data[5]` 序号 + `data[6]` 合帧执行回执（`0x80 | (seq & 0x7f)`）。
    - 从节点收到 `0x741` 后按 `320 / 450 / 580 / 710 / 840 µs`（ID `2 / 3 / 5 / 6 / 7`）错峰发帧，单机无 `0x741` 时自动 1 kHz 自由运行。

## 2. 验证范围与边界

- **主机 C 回归**（`gcc -std=c11 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -O2`，`2808` 与 `4015` 双配置 + `CAN_GROUP_CURRENT_ENABLE=0` + `MOTOR_SPEED_USE_PLL=1`）：
  - `test_foc`、`test_foc_parameters`、`test_app`、`test_can_protocol`、`test_can_stack` 全部通过。
- **Python 协议与参数契约测试**：`test_can_master.py` + `test_can_parameter_catalog.py` 29/29 通过，`tools/generate_parameters.py --check` 通过。
- **STM32F103C8T6 固件交叉编译**（`arm-none-eabi-gcc -Os -Wall -Wextra -Werror`）：
  - `2808`：`34.5 KB` Flash / `6.3 KB` RAM，零警告通过；
  - `4015`：`34.0 KB` Flash / `6.3 KB` RAM，零警告通过。
- **边界说明**：以上为软件主机回归与交叉编译验证；实板装机后的原地驻停幅值、温升与长时带载效果待烧录实测确认。
