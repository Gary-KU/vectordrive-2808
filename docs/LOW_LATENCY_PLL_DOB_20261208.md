# 2026-12-08 低延迟电流直通、PLL 测速与 2808 轮毂端 1 kHz DOB 更新说明

本次更新（提交 `edcc1f9`）面向 `2808`（轮毂）与 `4015`（髋关节）双电机固件，重点解决轮腿机器人原地驻停和动态平衡中的**驱动器端延迟**与**低速静摩擦/齿槽死区**问题，同时保持原有 9 项 CAN 参数协议及 STM32F103C8T6 2 kHz 电流环 ISR 时序边界不变。

## 1. 改动内容

### 1.1 `IQ_SLEW` 支持 `0.0 A/s` 无斜坡直通，范围放宽至 `0.0 ~ 500.0 A/s`
- **旧问题**：参数 #5 `IQ_SLEW` 范围固定为 `0.01 ~ 10.0 A/s`（默认 `1.0 A/s`），且 `foc.c` 无 `0.0f` 直通逻辑。上位机或主控写入 `0.0f`（关闭斜坡）或 `30.0f` 时会被参数校验直接拒绝。
- **本次修改**：
  - `config/parameters.json` 及生成文件（`software/Config/parameter_catalog.def`、`examples/parameter_catalog.py`）：范围调整为 `0.0 ~ 500.0 A/s`（默认值保持 `1.0 A/s` 以兼容既有上电行为）。
  - `software/Control/Src/foc.c`：`config_valid()` 允许 `iq_slew_a_per_s >= 0.0f`；`Foc_Step()` 在 `iq_slew_a_per_s == 0.0f` 时直接令 `iq_reference_a = target_iq_a`，实现无斜坡直通。

### 1.2 20 ms 速度低通替换为二阶临界阻尼 PLL 测速（2808 / 4015 通用）
- **旧问题**：`poll_encoder()` 采用角度差分 + `MOTOR_SPEED_FILTER_TAU_S = 0.02f`（20 ms 一阶低通），给 CAN 回传转速及电角度外推引入约 20 ms 相位滞后。
- **本次修改**：
  - `software/Config/motor_setup.h`：新增 `MOTOR_SPEED_PLL_BW_RAD_S = 200.0f`（约 32 Hz）。
  - `software/App/Src/app.c`：在 1 kHz 前台 `poll_encoder()` 中运行二阶临界阻尼锁相环（带 `bw * dt <= 0.5` 稳定性钳位），保留原有 200 rad/s 异常跳变保护；速度相位滞后由 ~20 ms 降至 ~5 ms（匀速零稳态滞后），且 **0 µs 额外 2 kHz ISR 开销**。

### 1.3 `2808` 轮毂端 1 kHz 局部动量扰动观测器（DOB）
- **背景**：轮毂电机存在静摩擦与齿槽转矩；若完全依赖上位机 200 Hz LQR 跨 CAN 补偿，环路延迟会限制补偿带宽。
- **本次修改**：
  - `software/Config/motor_setup.h`：
    - `MOTOR_MODEL == MOTOR_MODEL_2808` 默认启用 `MOTOR_WHEEL_DOB_ENABLE = 1`；
    - `MOTOR_MODEL == MOTOR_MODEL_4015` 默认 `MOTOR_WHEEL_DOB_ENABLE = 0`（髋关节承受腿部重力与地面反力，不适用自由轮惯量 DOB）。
    - 默认参数：`MOTOR_WHEEL_DOB_BW_RAD_S = 40.0f`，`MOTOR_WHEEL_DOB_INERTIA_A_S2_RAD = 0.0133f`，`MOTOR_WHEEL_DOB_LIMIT_A = 0.18f`，`MOTOR_WHEEL_DOB_GAIN = 0.85f`。
  - `software/App/Src/app.c`：在 1 kHz 前台 `poll_encoder()` 中按隐式一阶 Q 滤波器计算 `d_hat`（带抗饱和限幅），仅在 `FOC_MODE_CURRENT` 生效，停机/故障/切换模式自动清零，**0 µs 额外 ISR 开销**。如需纯电流台架对照，编译时可加 `-DMOTOR_WHEEL_DOB_ENABLE=0`。

## 2. 验证范围与边界

- **主机 C 回归**（`gcc -std=c11 -Wall -Wextra -Werror -O2`，`2808` 与 `4015` 双配置）：
  - `test_foc`（新增 `test_zero_iq_slew_direct_bypass`）、`test_foc_parameters`、`test_app`、`test_can_protocol`、`test_can_stack` 全部通过。
- **Python 参数契约测试**：`tests/test_can_parameter_catalog.py` 10/10 通过，`tools/generate_parameters.py --check` 通过。
- **STM32F103C8T6 固件交叉编译**（`arm-none-eabi-gcc -O2 -Wall -Wextra -Werror`）：
  - `2808`：`43,064 B` Flash / `5,124 B` RAM，零警告通过；
  - `4015`：`42,504 B` Flash / `5,116 B` RAM，零警告通过。
- **边界说明**：以上为软件主机回归与交叉编译验证；实板装机后的原地驻停幅值、温升与长时带载效果待烧录实测确认。
