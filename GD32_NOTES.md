# GD32C103CBT6 电驱移植说明

目标为 LQFP48、8 MHz HXTAL、128 KiB Flash 和 32 KiB SRAM。工程独立构建，不引用 stm32 目录和器件包。参考 [GD32C103xx Datasheet Rev 2.1](https://www.gd32mcu.com/data/documents/datasheet/GD32C103xx%20Datasheet_Rev2.1.pdf) 和 [GD32C10x User Manual Rev 2.0](https://www.gd32mcu.com/data/documents/userManual/GD32C10x_User_Manual_Rev2.0.pdf)。本地文件分别保存在 datasheets/275.pdf 与 datasheets/269.pdf。

## 构建与复现

在 gd32 根目录用 PowerShell 执行。需要 PATH 可见的 Arm GNU gcc、objcopy、size、nm、readelf、objdump，主机 gcc、Python 和 Windows Python Launcher。完整测试使用本机 py -3.12，包括 GUI 模块测试。

~~~powershell
python host/tools/generate_parameters.py --check
powershell -NoProfile -ExecutionPolicy Bypass -File build.ps1 -All
powershell -NoProfile -ExecutionPolicy Bypass -File verify.ps1
~~~

单独构建用 `.\build.ps1 -Motor 4015 -Mode Classic`。默认 `.\build.ps1` 为 2808 FD BRS，反馈 1000 µs。FD 可选 `-FeedbackUs 2000`。不同参数的单目标构建会覆盖同名目标产物。恢复发布组合请再次运行 verify.ps1。

**烧录不要整片擦除。** 只擦应用实际占用的页，BIN 从 0x08000000 写入，优先用带地址的 HEX。换芯片后不要直接复制其他电机的零位。空白板默认 ID 1，逐板设号再接多节点。发布脚本关闭上电自动对齐，仍在开机执行零电流偏置校准。需要显式标定、确认相序和方向，并取得有效零位。可选 -BootAlign 会使无标定且满足门控的真上电板主动对齐，不能用于首次带负载验证。

## 时钟和板级差异

|功能|配置|
|---|---|
|启动|复位入口首先调用 SystemInit，CPACR CP10/CP11 全访问加 DSB/ISB，然后初始化数据和 BSS。Board_Init 先将 PA4 拉低|
|时钟|HXTAL 8 MHz /2 ×30，PLLMF=11101，FMC 3 等待周期。SYSCLK、AHB、APB2 各 120 MHz，APB1 60 MHz，APB1 定时器 120 MHz，ADC 30 MHz|
|PWM|PA0/PA1/PA2 对应 TIMER1 CH0/1/2，中心对齐，CAR=3000，最大 CV=2670。PA4 高使能|
|采样|PB0 ADC0 IN8 为 U，PB1 ADC1 IN9 为 W。10 mΩ ×50，按原板极性换算，V=−U−W|
|编码器|PB6/PB7，I2C0 400 kHz，DMA0 CH6，外部上拉，AS5600 7 位地址 0x36|
|CAN0|PA11 RX、PA12 TX，详见 [协议文档](GD32_CANFD_PROTOCOL.md)|
|其他|PA9/PA10 USART0 115200 8N1、PC13 LED、PB12 按键，保留 SWD|

**芯片不支持所要求的双 ADC 注入模式。** 手册 §12.5.2、§12.7 的 ADC_CTL0 将 SYNCM 0001…0101 列为保留，所用替代模式为 0110 双 ADC 常规并行。ADC0 的 ETSRC 没有 TIMER1_TRGO。TIMER1 CH3 内部 PWM0 下降计数到 2994 时产生 O3CPRE 上升沿，经 TIMER2 ITI1 重启产生更新 TRGO，送 ADC0 ETSRC=100。ADC1 选择软件触发源，两侧均开启外触发。ADC0 按手册置 DMA 位，在 EOC 中断单次读 32 位 RDATA，低半字 U、高半字 W。检查从 ADC EOC、超时和重入。未占用 AS5600 的 DMA 通道。

20 kHz 每拍 6000 个 CPU 周期。89% 占空比最短低端窗 660 tick 即 5.50 µs。静态断言以 336 tick 建立、26 个 ADC 时钟即 104 tick 采样转换、28 tick 联动预算和 192 tick 余量合计 660 tick。2.80 µs、0.867 µs、0.233 µs、1.60 µs 均为设计预算。触发传递、模拟前端建立及开关噪声需在实际板上验证。

## 控制与保护

- 载波 ISR 每拍采样、相过流判断，闭环模式每拍做 FP32 Clarke/Park、PI、d 轴优先电压圆、条件抗饱和和 SVPWM。用硬件单精度乘法和开方，正余弦查表插值。2 kHz PendSV 管理状态、对齐和参数，速度外环分频到 1 kHz。FAST 从最新载波读取未滤波 Iq。
- 2808 采用 7 极对，**用户确认线间 9 Ω，每相 4.5 Ω**，每相 1.7 mH。按 Kp=2πfL、Ki=2πfR 和 400 Hz 得 4.272566 与 11309.73，20 kHz 每拍积分系数 0.565487。400–600 Hz 可通过 -BandwidthHz 调整。请求上限 2.5 A。
- 4015 采用 11 极对，R、L 尚未实测，保留 Kp=1、Ki=1000，2.3 A 峰值。对齐阶段使用独立的保守增益约束。-Decouple 开启 −ωeLiq、+ωeLid 解耦，默认关闭。4015 启用时必须另外提供实测每相 -PhaseR 和 -PhaseLmH，两个型号不能共用一套绕组输入。
- 4015 每拍对 max(Id²+Iq², Iref²) 超出 1.608² 的部分积分，低于额定值时衰减，按 mA² 样本累计。阈值为 (2.3²−1.608²)×0.5=1.352168 A²s。冷态恒定 2.3 A 第 10000 拍锁停，实测电流更高或有余热可提前。STOP/CLEAR 不瞬间消除热量。掉电冷启动会丢失 RAM 热历史。此预算没有测温能力。
- 正常采样前先做 1024 组偏置统计。32 counts 贴轨裕量，U/W/重构 V 软件瞬时相过流 2.8 A，固定门限不接受参数上调。FWDGT 独立看门狗要求采样继续更新才能喂狗。保留编码器有效性、零位、CAN 会话隔离、过期停机及故障门控。
- 母线默认 14 V，参数 9 对应实测母线，修改会使原运行零位失效。电压限制还受 Vbus × 0.89/√3 限制。14 V 时约 7.19 V。仅按每相 4.5 Ω 估算，静止稳态对应约 1.60 A，2.5 A 是命令上限，不代表可持续跟踪该电流。
- 编码器开机读改写并校验 CONF 的 SF=11。500 µs 周期执行 0x0B…0x0D 连读，记录读地址 ACK 的微秒时间。该时间为传输观测点，无法获知传感器内部精确转换时刻。方向处理后的原始角用于对齐，RAW12 原样上报。二阶 PLL 用匹配离散极点，wn=2πf，Kp=√2 wn，Ki=wn²，阻尼 0.7071。用实际时间差预测并处理跨圈，按样本年龄及每载波角速度预测 FOC 电角度。参数 10 保留 speed_filter_hz 名称，范围 20–120 Hz，默认 60 Hz。连续模型低频群延迟约 3.75 ms，另有传感器和调度延迟。

~~~powershell
python software/Final/tools/tune_current.py --r-ohm 4.5 --l-mh 1.7 --hz 400
~~~

参数 1、2 可在 STOP 下通过 A1 调整。编辑 host/config/parameters.json 后运行生成脚本去掉 --check 再检查。型号宏优先于通用目录中的缺省值，实际板上值应通过参数读取确认。保留旧版 Classic A1 桌面工具，新增离线 FD 编解码，尚未把桌面硬件后端改为 FD 发包器。

## Flash

|范围|用途|
|---|---|
|0x08000000–0x0801DFFF|120 KiB 应用，链接断言防重叠|
|0x0801E000–0x0801EFFF|标定区，2 × 2 KiB，24 B 记录|
|0x0801F000–0x0801FFFF|节点区，2 × 2 KiB，16 B 记录|

手册第 2 章给出 1 KiB 物理页，默认每个逻辑页擦两次。确认是 2 KiB 物理页的器件才可编译定义 GD_FLASH_PAGE_BYTES=2048。FMC_WS.PGW=1，四个连续半字暂存后对齐写两个 32 位字，回读比较，最后一个双字含 CRC 与提交标志。新页有效前保留原页。保存只在停机维护路径执行，输出关闭后复位。

## 实板验收顺序

1. 先断开动力输出，确认上电 PA4 保持低，核对晶振、实际 PWM 周期、三相极性和双 ADC 采样点。检查 board_adc_irq_count、board_adc_entry_min_cycles、board_adc_entry_max_cycles、board_adc_sync_error_count 与 board_adc_elapsed_overrun_count。目标每秒 20000 拍，间隔约 6000 周期。board_adc_isr_max_cycles / 120 给出 µs，另计中断进出开销。
2. 检查 AS5600 总线与磁铁状态、g_bench_encoder_valid、g_bench_encoder_invalid、g_bench_encoder_missed_slots。对每块板单独检查节点和校准区。实测电流极性、偏置、母线参数后再按原流程标定。
3. 现有 H7 先用 Classic。切 FD 前确认所有节点、分析仪、线束、终端和收发器支持相应速率，核对器件后缀及 I/O 电平。参考 [NXP TJA1051](https://www.nxp.com/docs/en/data-sheet/TJA1051.pdf) 和 [SIT1044T 型号资料](https://www.lcsc.com/product-detail/C2922539.html)。先在停机下发送掩码为 0 的同步帧，核对六个节点 FAST 间隔和 g_feedback_wire_ok、g_feedback_wire_failed、g_feedback_wire_timeout。测量 TDCV、错误计数和真实仲裁延迟。
4. 固定台架并具备独立断电条件后，先验证零目标、STOP、超时和故障关断，再从小电流开始验证。没有完成实板时序、限流和保护核验前，不应把主机模型结果当作可直接装车的证据。
