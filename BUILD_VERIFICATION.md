# GD32C103CBT6 构建与主机验收

使用 Windows PowerShell 和 arm-none-eabi-gcc 10.3.1，执行 [verify.ps1](verify.ps1) 成功，退出码 0。构建参数包括 -O2、-mcpu=cortex-m4、-mthumb、-mfpu=fpv4-sp-d16、-mfloat-abi=hard、-fno-math-errno 和 -Werror。未开启 fast-math，无动态堆分配。发布组合关闭自动对齐、开环自测和电感解耦。

|目标|Flash 字节|静态 RAM 字节|含预留 4 KiB 栈的 RAM 字节|下载文件|
|---|---:|---:|---:|---|
|2808 FD BRS|52932|4424|8520|[HEX](build/2808-FD/GD32C103-2808-FD.hex)|
|4015 FD BRS|53508|4432|8528|[HEX](build/4015-FD/GD32C103-4015-FD.hex)|
|2808 Classic|52220|4424|8520|[HEX](build/2808-Classic/GD32C103-2808-Classic.hex)|
|4015 Classic|52828|4432|8528|[HEX](build/4015-Classic/GD32C103-4015-Classic.hex)|

**禁止整片擦除。** 应用上限 120 KiB，保留 0x0801E000–0x0801FFFF 的两个双页日志。栈为链接预留，实际栈峰值待测。每个目录还含 BIN、ELF、MAP。见 [构建日志](build/Release.log) 和 [BIN SHA-256](build/images.log)。

## 验证记录

|检查|结果和证据|
|---|---|
|参数源同步|python host/tools/generate_parameters.py --check 通过。参数 10 默认 60 Hz，20…120 Hz|
|2808 / 4015 C 测试|[2808](build/test2808.log) 和 [4015](build/test4015.log) 通过。含电压圆、抗饱和、交叉解耦、采样窗断言、检测故障、参数、App、A1、上电、双页日志断电与磨损测试|
|CAN0 收发|[六种组合](build/testgd.log) 通过。两种型号各测 Classic 2 ms、FD 1 ms、FD 2 ms。模拟寄存器及 FD 流端口，调用实际 RX ISR、App、载波和发包代码，检查结构偏移、时序字段、广播校验、掩码、重复、乱序、回绕、超时、echo 和时隙|
|故障诊断|[普通与长记录](build/diag.log) 通过。包括 EN 先关断、首故障冻结与编码器丢失|
|主机工具|[214 项 Python 测试](build/python.log) 通过，含广播向量与有符号 FAST 解码|
|成品镜像|[检查脚本](host/tools/verify_images.py) 验证四个 ELF 的向量、v7E-M、单精度硬浮点 ABI、电流 ISR 乘法与开方、堆符号、栈边界、HEX 校验和与 BIN 对照、Flash 边界|

2808 固定转子 R/L 模型采用用户确认的每相 4.5 Ω、1.7 mH，包含一拍执行延迟，+1 A 到 −1 A 的 10%–90% 用时 0.700 ms。测试的其余时间留给稳态收敛。4015 缺少实测 R/L，不给出虚构的阶跃时间。4015 热预算用 20 kHz 的第 10000 拍触发断言，同时验证冷却和 d 轴负荷。

2 kHz 角度输入按 12 位量化，并叠加周期性的 ±1 count 扰动。60 Hz PLL 在 0→20 rad/s 阶跃下到 90% 用时 7.00 ms，稳态速度误差 RMS 0.0713 rad/s。另测 20…120 Hz、角度与时间戳回绕、重复和超期。

这些是构建、主机模型及模拟寄存器结果。未烧录、未通电驱动，未验证模拟前端、电机实际响应、FOC 中断最坏耗时、六节点总线实际频率和抖动、Flash 真掉电。双 ADC 使用常规并行同步，原因和实板步骤见 [移植说明](GD32_NOTES.md)。
