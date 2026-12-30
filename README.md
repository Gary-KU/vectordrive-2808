# VectorDrive GD32 · 矢驱（GD32C103 CAN-FD 低延迟 FOC 驱动板）

**从 STM32F103 全面重构升级至 GD32C103CBT6 的 20 kHz FOC + 1 kHz CAN-FD 紧凑型电驱项目。** 沿用原有四层板（DRV8313 + 双路低侧电流采样 + AS5600），将主控原位替换为 Cortex-M4F 120 MHz + 硬件 FPU + 原生 ISO CAN-FD 芯片，同时支持 **2808 轮毂电机（7 极对）** 与 **4015 髋关节电机（11 极对）**，将实车端到端闭环总延迟从旧版的 **20–30+ ms** 压降至 **3.3–4.1 ms**。

> **仓库分支说明**
> - **`main` / `gd32-canfd`（当前默认分支）**：**GD32C103CBT6 + 20 kHz 电流环 + 4 kHz 编码器 + 150 Hz PLL + 1M/2M CAN-FD BRS** 全新低延迟版本。
> - **`stm32f103-classic`**：完整归档原 STM32F103C8T6 + Classic CAN 1 Mbps 历史工程（含旧版桌面端与测试记录）。

[CAN-FD 协议文档](GD32_CANFD_PROTOCOL.md) · [GD32 移植与硬件说明](GD32_NOTES.md) · [构建与回归验证](BUILD_VERIFICATION.md) · [预编译 2 Mbps 固件](firmware/gd32c103/) · [历史 STM32F103 分支](../../tree/stm32f103-classic)

---

## 一、为什么要换掉 STM32F103？对旧版代码的反思与批判

旧版基于 **STM32F103C8T6（Cortex-M3, 72 MHz, 无硬件 FPU, 仅 Classic CAN 1 Mbps）** 的工程虽然完成了基础台架闭环，但真正装到 **1.20 kg 轮腿机器人** 上跑高动态站立与强化学习（RL）控制时，暴露出大量架构、时延与安全层面的硬伤：

| 维度 | 旧版 STM32F103 工程的问题（批判） | 新版 GD32C103 工程的重构方案 |
| :--- | :--- | :--- |
| **MCU 与电流环** | Cortex-M3 无 FPU，软件浮点算力见底，电流环只能跑 **2 kHz（500 µs/拍）**；实际电流换向高达 **10–16 ms**，动态响应拖尾严重。 | 原位换装 **GD32C103CBT6（Cortex-M4F, 120 MHz, 硬件 FP32）**，电流环提速 10 倍至 **20 kHz（50 µs/拍）**、400 Hz 带宽，实测 `+1 A → -1 A` 换向 **`0.70 ms`**（快 15–20 倍）。 |
| **速度观测器** | 速度反馈默认采用 **25 Hz 一阶低通滤波**，仅这一级就带来 **`6.37 ms`** 群延迟；且编码器读取存在“单拍未就绪就直接判无效”的逻辑缺陷（仅 500 µs 抖动即可误停机，远早于 5 ms 配置超时）。 | 升级为 **I²C 400 kHz + DMA 4 kHz（250 µs）非阻塞采样** + **150 Hz 匹配离散极点二阶 PLL**，群延迟压至 **`~1.5 ms`**、静止速度噪声仅 **`0.071 rad/s` RMS**；同时严格区分 `BUSY`、传感器故障与 5 ms 真超时。 |
| **CAN 通信架构** | Classic CAN 1 Mbps 负载上限 8 字节，6 轴下发必须拆成 `0x090`/`0x091` 两帧，回传挤占总线，多轴串行等待与错相明显，实际只能跑 500 Hz。 | 升级 **ISO CAN-FD（1M 仲裁 / 2M 数据 BRS）**，单帧 **20 字节 `0x092`** 同步下发 6 轴目标 + 6 节点 **TDMA 错峰 `0x740+n`** 1 kHz 零碰撞回传。 |
| **急停与安全链** | ① CAN 丢帧清空队列可能把有效急停一并丢掉；② 普通 `STOP` 与 `ESTOP` 共用槽位，`STOP` 可覆盖待执行的 `ESTOP`；③ 2808 缺少软件热积累保护；④ 失效电角度零点在特定路径下可能重新生效。 | ① 独立 `estop_rx_queue` + `App_LatchEmergencyStop()` 不可覆盖锁存 + `estop_generation` 防竞态 + ESTOP ACK 最高发送优先级；② 2808 / 4015 均补齐 **$I^2t$ 热保护** + `3.0 A` 瞬时相过流硬跳闸；③ 统一零点一次性生效与失效语义；④ 修复主控热重启跨会话锚点误锁 `RX_LOSS`。 |
| **硬件浮点隐患** | `foc.c` 的 `limit_current_voltage()` 直接写 `sqrtf(limit*limit - vd*vd)`，x86 主机仿真测不出来；但在 Cortex-M4F 硬件 FMA（`vnmul + vfma`）下，校准起步 `vd == limit` 时舍入差产生 `-1e-14`，送入 `vsqrt.f32` 直接输出 `NaN` 触发 `FOC_FAULT_NUMERIC (0x20)`。 | 实板抓包 + 反汇编定位后补齐 `remaining_squared <= 0.0f` 保护，彻底杜绝硬件 FMA 负数开方 `NaN`。 |

---

## 二、为什么要死磕时延优化？

你这台轮腿机器人整机仅 **1.20 kg**，转动惯量小，倒立摆倾倒与轮端快速纠偏的主要动态频率在 **5–10 Hz**。在闭环控制中，纯时间延迟 $\Delta t$ 会直接转化为频率相关的**相位滞后**：

$$\Delta\phi = 360^\circ \times f \times \Delta t$$

- **旧链路（总延迟 20–30+ ms）**：在 **8–10 Hz** 纠偏频段，相位滞后高达 **75°–108°**。一旦相位落后接近或超过 **90°**，原本用于稳定车身的“阻尼刹车力矩”就彻底反相变成了**正反馈**——机身已经回正、算法要求反向刹车，电机旧电流还在往反方向推，实车表现为**剧烈高频抽搐、过冲震荡甚至直接发散摔车**。
- **新链路（总延迟 3.3–4.1 ms）**：在 10 Hz 动态下，相位滞后直接从 **~100°** 骤降至 **~12°–15°**，相位裕度大幅拓宽，无论是 1 kHz LQR 还是强化学习（RL）策略都能获得干净跟手的阻尼响应。

---

## 三、核心优化硬核拆解

### 1. 电机 FOC 频率与载波同步采样（2 kHz → 20 kHz）

- **主频与缓存**：GD32C103CBT6 配置 8 MHz 外部晶振经 PLL 倍频至 **120 MHz**（APB1 = 60 MHz，APB2 = 120 MHz，ADC = 30 MHz），保留 `FMC_WS` I/D Cache 与预取加速（实读 `FMC_WS = 0x8633`）。
- **PWM 载波与采样窗口**：`TIMER1` 中心对齐 PWM **20 kHz**（`CAR = 3000`，每拍 `6000` 个 CPU 周期 = **`50 µs`**）。最大占空比限制在 **89%**（`CV_max = 2670`），确保每个下桥臂导通谷底都拥有 **`5.50 µs`（660 tick）** 的确定性采样窗：
  - 模拟前端建立预算：`2.80 µs`（336 tick）
  - 双 ADC 采样 + 转换：`0.87 µs`（104 tick）
  - 硬件触发联动：`0.23 µs`（28 tick）
  - 安全余量：`1.60 µs`（192 tick）
- **绕开 GD32 双 ADC 注入限制**：GD32C103 硬件不支持 STM32 的双 ADC 注入并行同步模式，改由 `TIMER1 CH3`（下降计数 `2994`）→ `TIMER2 ITI1` → `ADC0/ADC1` 常规并行双采样触发，在 ADC0 EOC 中断单次读取 32 位 `RDATA` 同时拿到 U/W 两相电流。
- **双速率解耦架构**：
  - **20 kHz 载波 ISR（最高优先级 0）**：每 `50 µs` 完成双相采样、重构 $I_v = -I_u - I_w$、`3.0 A` 瞬时相过流判断、FP32 Clarke/Park、d 轴优先电压圆限幅、条件抗饱和电流 PI、正余弦查表插值与 SVPWM 更新。**实板 DWT 实测 ISR 耗时仅 `382–419 cycles`（`3.2–3.5 µs`），CPU 占用 < 7%**。
  - **2 kHz PendSV（优先级 2）**：管理状态机、电角度对齐、参数读写与 1 kHz 速度外环。
- **400 Hz 带宽零极点对消 PI 整定**（$K_p = 2\pi f_{bw} L_Y,\ K_i = 2\pi f_{bw} R_Y$）：
  - **2808（7 极对）**：实测线电阻 $9.0\ \Omega$ → $R_Y = 4.5\ \Omega, L_Y = 1.7\ \text{mH}$ ⇒ **`Kp = 4.273`, `Ki = 11309.7`**，请求上限 `2.5 A`，热保护 `1.2 A` 连续 / `2.5 A` 持续 `3 s`。
  - **4015（11 极对，角接换算等效星接）**：$R_{LL} = 3.6\ \Omega\ (R_\Delta = 5.4\ \Omega) \Rightarrow R_Y = 1.8\ \Omega$，$L_\Delta = 1.3\ \text{mH} \Rightarrow L_Y = 0.4333\ \text{mH}$ ⇒ **`Kp = 1.089`, `Ki = 4523.9`**，请求上限 `2.3 A`，热保护 `1.608 A` 连续 / `2.3 A` 持续 `2 s`。
  - **实测电流响应**：无 `Iq_slew` 限速，2808 实测 `+1 A → -1 A` 换向（10%–90%）仅 **`0.70 ms`**；H7 1 kHz 阶跃实测 `-600 mA` 跟踪误差 `< 1%`（`-599 / -600 / -597 / -594 mA`），零超调、零震荡。

---

### 2. 编码器高频 DMA 采样与 150 Hz 二阶 PLL（6.37 ms → 1.5 ms）

- **传感器配置**：AS5600（12-bit, 4096 CPR）开机通过 I²C 写入并回读校验 `CONF.SF = 11`（最小 2× 内部慢滤波，压低芯片内部延迟）。
- **4 kHz 非阻塞 DMA 读取**：
  - `I2C0` 运行在 **400 kHz 快速模式**，配合 **`DMA0 CH6`** 周期连读角度寄存器，**采样率提至 4 kHz（每 `250 µs` 一拍）**，单次传输约 `150–180 µs`，在地址 ACK 处打微秒级时间戳。
  - 修复 GD32 I²C 硬件 `ADDSEND` 必须连续双读 `STAT0 → STAT1` 的坑，并在异常恢复时执行前台 9-clock SDA 总线解锁；**实板实测连续数万帧 `dma_error = 0`**。
- **150 Hz 匹配离散极点 Type-II PLL**：
  - 放弃延迟巨大的 25 Hz 一阶低通（群延迟 `6.37 ms`），改为临界阻尼二阶 PLL（$f_n = 150\ \text{Hz}$，$\omega_n = 2\pi f_n$，$K_p = \sqrt{2}\omega_n$，$K_i = \omega_n^2$，$\zeta = 0.7071$），使用按实际样本间隔 $\Delta t$ 精确解析离散化的极点系数：
    $$a = \frac{K_p}{2},\quad r = e^{-a\Delta t},\quad \alpha = 1 - r^2,\quad \beta = 1 - 2r\cos\!\left(\sqrt{K_i - a^2}\,\Delta t\right) + r^2$$
  - 结合样本年龄与角速度，在每拍 20 kHz 载波 ISR 中对 FOC 电角度做前馈预测，消除 I²C 读数龄期导致的相角滞后。
  - **实测效果**：速度群延迟从 `6.37 ms` 降至 **`~1.5 ms`**（在 4015 撤使能阶跃实测中 `1.5–2.0 ms` 内即跟随到底），静止速度噪声仅 **`0.0713 rad/s` RMS**。

---

### 3. CAN-FD 逐 Bit 帧结构拆解与延迟精确计算

为了让 6 轴电驱稳定跑在 **1 kHz（1.0 ms 控制周期）** 且零丢包，我们对总线做了逐 bit 级的协议重构与时序预算：

#### （1）为什么 Classic CAN 1 Mbps 跑不动 6 轴 1 kHz？
标准 Classic CAN（11 位 ID，8 字节数据，1 Mbps = `1.0 µs/bit`）的每一 bit 结构为：

| 字段 | SOF | ID | RTR | IDE | r0 | DLC | DATA (8 B) | CRC | CRC_DEL | ACK | ACK_DEL | EOF | IFS | **合计（不含填充）** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **位数 (bits)** | 1 | 11 | 1 | 1 | 1 | 4 | 64 | 15 | 1 | 1 | 1 | 7 | 3 | **111 bits** |

- 计入约 10%–15% 的动态位填充（Stuff Bits），每帧 Classic 8 B 实际占用 **125–135 bits ≈ `125–135 µs`**。
- 6 轴下发需要 2 帧分组指令（`0x090`/`0x091`）≈ **`270 µs`**，6 轴回传需 6 帧 ≈ **`800 µs`**，光纯报文时长就超过 **`1.07 ms`**，根本装不进 1 ms 周期，还存在严重的左右轴串行错相。

#### （2）ISO CAN-FD（`1M 仲裁 / 2M 数据 BRS`）逐 Bit 延迟精确计算

CAN-FD 通过 **BRS（Bit Rate Switch）** 位在帧内动态提速：仲裁段和尾段保持 `1 Mbps`（`1.0 µs/bit`）兼容仲裁与应答，**数据段切至 `2 Mbps`（`0.5 µs/bit`）**，并将 6 轴指令合并进**单帧 20 字节广播帧 `0x092`（DLC = 11）**。

**A. 主控 6 轴广播帧 `0x092`（20 B，DLC = 11，1M/2M BRS）逐 Bit 计算：**

| 阶段 | 速率 | 包含字段与位数（bits） | 不含动态填充 | 计入动态填充（估算） | 物理时长 |
| :--- | :---: | :--- | :---: | :---: | :---: |
| **仲裁段** | 1 Mbps (`1.0 µs/bit`) | `SOF(1) + ID(11) + RRS(1) + IDE(1) + FDF(1) + res(1) + BRS(1)` | 17 bits | ~18–19 bits | **`~18–19 µs`** |
| **数据段** | 2 Mbps (`0.5 µs/bit`) | `ESI(1) + DLC(4) + DATA(20×8=160) + StuffCount(4) + CRC21(21) + FixedStuff(6)` | 196 bits | ~210–222 bits | **`~105–111 µs`** |
| **尾段** | 1 Mbps (`1.0 µs/bit`) | `CRC_DEL(1) + ACK(1) + ACK_DEL(1) + EOF(7) + IFS(3)` | 13 bits | 13 bits | **`13 µs`** |
| **总计** | — | **单帧同步下发全部 6 轴电流目标** | **226 bits** | **~241–254 bits** | **`~136–143 µs (0.13–0.14 ms)`** |

> `0x092` 载荷布局：`[0..3]` 魔数 `"GDC1"`、`[4..5]` 15-bit 递增序号、`[6]` 6 轴使能掩码（`0x77`）、`[7]` 保留 `0`、`[8..19]` 6 路 `int16 mA` 目标电流。一帧到达所有 6 块板，彻底消除多帧下发的串行等待。

**B. 电机高速回传帧 `0x740+n`（8 B，DLC = 8，1M/2M BRS）逐 Bit 计算：**

| 阶段 | 速率 | 包含字段与位数（bits） | 不含动态填充 | 计入动态填充（估算） | 物理时长 |
| :--- | :---: | :--- | :---: | :---: | :---: |
| **仲裁段** | 1 Mbps (`1.0 µs/bit`) | `SOF(1) + ID(11) + RRS(1) + IDE(1) + FDF(1) + res(1) + BRS(1)` | 17 bits | ~18–19 bits | **`~18–19 µs`** |
| **数据段** | 2 Mbps (`0.5 µs/bit`) | `ESI(1) + DLC(4) + DATA(64) + StuffCount(4) + CRC17(17) + FixedStuff(5)` | 95 bits | ~102–108 bits | **`~51–54 µs`** |
| **尾段** | 1 Mbps (`1.0 µs/bit`) | `CRC_DEL(1) + ACK(1) + ACK_DEL(1) + EOF(7) + IFS(3)` | 13 bits | 13 bits | **`13 µs`** |
| **总计** | — | **包含原始角(12b) + 速度(15b) + 未滤波 Iq(13b) + 序号(8b) + 回显(8b) + 实时健康(8b)** | **125 bits** | **~133–140 bits** | **`~82–86 µs (0.085 ms)`** |

#### （3）6 轴 TDMA 错峰调度与 5 Mbps → 2 Mbps 的实机物理层调优
- **硬件 DWT 锚点 TDMA**：6 块驱动板在 `CAN0 RX0` 中断入口锁存 DWT 周期作为同步锚点，严格错峰 **`70 / 160 / 250 / 340 / 430 / 520 µs`** 入邮箱回传 `0x740+n`（槽间距 `90 µs > 86 µs` 帧长，理论与实测均**零碰撞**），低速状态/诊断/Trace 放在 `600–665 µs` 尾部按 `(seq & 7) == ID` 轮流发送。
- **为什么最终定型 `2.000 Mbps` 而不是 `5.000 Mbps`（实机重要经验）**：
  - 单板直连 H7 时，`5 Mbps`（70% 采样点）可做到零错帧；
  - 但 **5 块板并联上车线束**（标准首尾双 120 Ω = 60 Ω）后，多收发器容性负载与分叉反射使 `5 Mbps`（每 bit 仅 `200 ns`）无论怎么扫采样点（50%–80%）都会出现 ~4–5% 的数据段协议毛刺（`PED`）；
  - `3 Mbps` 无法被 H7 的 `50 MHz` FDCAN 时钟整除；而 **`2.000 Mbps`** 可被双端 **0.00% 精准整除**：
    - GD32（60 MHz APB1）：`BRP = 2, 1+10+4 = 15 TQ`（`SP = 73.3%`, `SJW = 4 = 133 ns`, `TDCO = 22`）
    - STM32H723（50 MHz FDCAN）：`BRP = 1, 1+17+7 = 25 TQ`（`SP = 72.0%`, `SJW = 7 = 140 ns`, `TDCO = 18`）
  - **代价与收益**：每比特宽度暴涨 2.5 倍至 **`500 ns`**，单帧广播仅增加 **`+0.06 ms`（60 微秒）**，实测 5 块板并联连续 **219,992 帧实现 `hal_err = 0 / err_irq = 0 / TEC = 0 / REC = 0 / 0 丢包`**，全部节点 `session_ready = 1` 稳锁！

---

## 四、优化前后实测数据总览

实测环境：**STM32H723VGT6 主控 + 5 块 GD32C103CBT6（ID 1/2/6 为 4015，ID 3/7 为 2808）并联总线，双端 120 Ω（60 Ω），1M/2M ISO CAN-FD BRS**：

| 关键性能指标 | 旧版（STM32F103 + Classic CAN） | 新版（GD32C103 + CAN-FD 2M） | 提升幅度 |
| :--- | :--- | :--- | :--- |
| **电流环控制频率 / 耗时** | 2 kHz（500 µs/拍，软浮点） | **20 kHz（50 µs/拍，ISR 3.2–3.5 µs）** | **10× 提频** |
| **电流换向（+1 A → -1 A）** | 10–16 ms | **0.70 ms**（实测 < 1 ms 达标，误差 < 1%） | **15–20× 提速** |
| **编码器采样 / 速度估计** | 低频 I²C + 25 Hz 低通（`6.37 ms`） | **4 kHz I²C DMA + 150 Hz PLL（`~1.5 ms`，噪声 0.071 rad/s）** | **4.2× 降延迟** |
| **CAN 单向控制下发** | ~0.27 ms（2 帧 Classic）+ 500 Hz 调度 | **`~0.13 ms`（单帧 20 B `0x092` 广播）+ 1 kHz 调度** | **2× 提频 + 同步** |
| **全车 TDMA 回传收齐** | > 0.8 ms，易拥堵 | **实测 `~0.46 ms`**（5 轴 `1→2→3→[5]→6→7` 零碰撞） | **稳跑 1 kHz** |
| **左右轮反馈错相（ID 3 ↔ 7）** | ~0.8–1.5 ms | **实测 `~0.28 ms`**（目标 ≤ 0.5 ms） | **3–5× 更同步** |
| **多板并联总线可靠性** | 存在 TX 丢弃 | **实测 219,992 帧 `0` 错帧、`0` 丢包、`TEC=0/REC=0`** | **全绿零错** |
| **观测 → 指令生效总延迟** | ~10–15 ms | 位置 **`1.1–1.9 ms`** / 速度 **`2.6–3.4 ms`** | **~5× 压缩** |
| **含电流换向端到端总延迟** | **20–30+ ms**（10 Hz 滞后 ~100°） | **`3.3–4.1 ms`**（10 Hz 滞后 ~13°） | **6–8× 压缩** |

---

## 五、快速构建、回归测试与烧录

### 1. 编译 4 套固件与运行完整主机回归
在仓库根目录运行（需 `arm-none-eabi-gcc`、主机 `gcc` 与 Python 3.12）：

```powershell
# 编译 2808/4015 的 FD 与 Classic 全部 4 套镜像
powershell -NoProfile -ExecutionPolicy Bypass -File build.ps1 -All

# 运行全套主机 C 回归、故障诊断测试、镜像校验与 Python 测试
powershell -NoProfile -ExecutionPolicy Bypass -File verify.ps1
```

### 2. DAPLink 安全烧录（严禁整片擦除！）
Flash 末尾 `0x0801E000–0x0801EFFF` 保存电角度校准日志，`0x0801F000–0x0801FFFF` 保存 CAN 节点 ID 日志。烧录前**必须先 `reset halt`**（确保 `FMC_WS.PGW` 复位为 0），且仅擦写程序区：

```powershell
# 2808 轮子（ID 3 / 7）
openocd -f interface/cmsis-dap.cfg -c "transport select swd; set CPUTAPID 0x2ba01477; source [find target/stm32f1x.cfg]; adapter speed 500; init; reset halt; flash write_image erase firmware/gd32c103/GD32C103-2808-FD.hex; verify_image firmware/gd32c103/GD32C103-2808-FD.hex; reset run; shutdown"

# 4015 髋关节（ID 1 / 2 / 5 / 6）
openocd -f interface/cmsis-dap.cfg -c "transport select swd; set CPUTAPID 0x2ba01477; source [find target/stm32f1x.cfg]; adapter speed 500; init; reset halt; flash write_image erase firmware/gd32c103/GD32C103-4015-FD.hex; verify_image firmware/gd32c103/GD32C103-4015-FD.hex; reset run; shutdown"
```

---

## 六、后续展望（Roadmap）

1. **编码器硬件升级（I²C → SPI 14-bit）**：下一版 PCB 计划将 AS5600（12-bit I²C @ 4 kHz）替换为 **MT6701 / MA730 / AS5048A（14-bit SPI）**，在 20 kHz 电流环 ISR 中同步读取（< 3 µs）；分辨率提升 4 倍、采样提速 5 倍后，PLL 带宽可拉升至 **300–400 Hz**（速度群延迟压至 `~0.6 ms`），将全链路端到端总延迟进一步推进至 **`~2.1–2.5 ms`**。
2. **更高频控制与电流环增强**：评估主控升级至 2–4 kHz 控制调度；在高速轮端工况开启 $d/q$ 轴反电势交叉解耦（`-Decouple`）；硬件增加实时母线电压 ADC 采样以替代固定母线参数，适配锂电池放电过程中的电压动态变化。
3. **硬件可制造性与总线 EMC 强化**：优化 LQFP48 第 18/19 脚（`PB0/PB1` U/W 采样）与第 5–9 脚（晶振/`NRST`/`VDDA`）的阻焊与布局防连锡设计；在 CAN 接口补齐低结电容 ESD/TVS 与共模扼流圈，提升多节点复杂线束在更高数据速率下的信号完整性。
4. **桌面工具原生 CAN-FD 化**：将 `host/desktop/` 桌面上位机从旧版 Classic PCAN 升级为原生支持 `PCAN-USB FD`（1M/2M BRS）、`0x092` 广播与 `0x740+n` 1 kHz 波形抓取的调试工具。
5. **整车 6 轴闭环与 RL Sim-to-Real**：基于本次实测锁定的 `3.3–4.1 ms` 延迟模型与 `0.70 ms` 电流动态，在仿真端重新训练并验证 1.20 kg 轮腿机器人的高动态站立、行进与抗扰动策略。

---

## 七、硬件工程与实物展示

[嘉立创 EDA 四层板工程](hardware/new_back_foc_small.epro2) · [原理图 PDF](hardware/VectorDrive_GD32C103.pdf) · [PCB 装配与钻孔图](hardware/PCB_GD32C103.pdf) · [原理图 BOM](hardware/BOM.csv)

U3 采用 **GD32C103CBT6**（LQFP48），U1 采用 **TJA1051T/3,118**（C58988）。U1 的 3 脚接 5 V，5 脚 VIO 接 3.3 V，C28 为 100 nF 去耦。采购时请保留 `/3` 后缀。电源采用 MP2359 和 SPX3819，电机驱动采用 DRV8313，保留 INA181A2 双路电流采样和 AS5600 编码器。

两只 JST SH 接口均为 1 mm 间距卧贴侧插。下表按 PCB 引脚编号排列，RX 和 TX 以电机板为准。

| 接口 | 型号 | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| CN2 串口 | SM03B-SRSS-TB(LF)(SN) · C160403 | RX / PA10 | TX / PA9 | GND | — |
| CN3 烧录 | SM04B-SRSS-TB(LF)(SN) · C160404 | 3.3 V | SWDIO / PA13 | SWCLK / PA14 | GND |

CN2 由两针改为三针，需更换线束。使用 3.3 V 串口适配器，TX 接板端 RX，RX 接板端 TX，并连接公共地。

CN1 和 J2 沿用原工程的“不加入 BOM”设置，装配图上标有红叉，备料时请单独核对这两个接口。

本版通过嘉立创 EDA 严格 DRC 和原理图与 PCB 网表核对。打样前请核实机壳侧向插拔空间。下方实拍和既有台架数据来自早期版本，本版尚未完成实板测试。

<img src="docs/images/board-motor-assembly.jpg" alt="VectorDrive 驱动板与电机装配实拍" width="600">

<details>
<summary>展开 PCB 装配图、位号图与原理图预览</summary>

| 顶面装配图 | 底面装配图 |
|---|---|
| ![PCB 顶面装配图](docs/images/pcb-view-1.png) | ![PCB 底面装配图](docs/images/pcb-view-2.png) |
| **顶面位号图** | **底面位号图** |
| ![PCB 顶面位号图](docs/images/pcb-view-3.png) | ![PCB 底面位号图](docs/images/pcb-view-4.png) |

![原理图预览](docs/images/schematic.webp)

</details>

## 来源与许可

本项目硬件设计参考遥想星空（`new_back_foc_small`，原理图保留 `Skythinker` 署名），在其基础上完成原理图调整、四层 PCB 重新布局、主控换代 GD32C103CBT6 及全套低延迟 FOC / CAN-FD 固件重构。固件所含 ARM CMSIS 文件保留原版权及许可，见 [software/Final/NOTICE.md](software/Final/NOTICE.md)。
