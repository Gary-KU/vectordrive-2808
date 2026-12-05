# 2808 CAN 错峰联测

2026-12-05，2808 ID 3 和 ID 7 与 H7 在同一条 1 Mbit/s 经典 CAN 总线上联测。对应 HEX 支持 500 Hz 合帧电流指令、1 kHz 错峰反馈，电机端电流斜率限制关闭。

| 节点 | 固件 |
| --- | --- |
| 2808 ID 3 | [2808-id3-follower.hex](../../../firmware/2026-12-05-can-phase/2808-id3-follower.hex) |
| 2808 ID 7 | [2808-id7-gap-slot.hex](../../../firmware/2026-12-05-can-phase/2808-id7-gap-slot.hex) |

HEX 仅包含应用区，地址范围为 `0x08000000–0x0800CB37`。按扇区擦除时保留 `0x0800F000–0x0800FFFF` 的电角度校准和 CAN ID。[SHA256 校验值](../../../firmware/2026-12-05-can-phase/SHA256SUMS)

## ID 3 电流跟踪

H7 下发斜坡指令，1 A 平台持续 190 ms。稳态平均反馈为 0.9996 A，范围为 0.990–1.008 A。指令到达 1 A 后约 7 ms，反馈达到 0.99 A。归零后约 12 ms，反馈降至 0.1 A 以内。试验期间编码器记录到约 2.9° 位移。[曲线数据 CSV](id3-iq.csv)

![ID 3 电流跟踪](id3-iq.png)

## ID 7 反馈

六台电机均接入总线，其中五台接收 0 A 指令。两组合帧指令实际各发送 499.1 Hz。错峰后，ID 7 实收反馈由 914.4 Hz 升至 994.4 Hz，10 秒内的序号缺口由 844 降至 48，最长反馈间隔由 5 ms 缩短至 3 ms。

![ID 7 错峰前后反馈](id7-can.png)

装车带载、持续运行及热性能待验证。[MyLegwheel 联测报告](https://github.com/Gary-KU/MyLegwheel/blob/bench/2026-12-05-can-phase/docs/bench/2026-12-05-can-phase.md)
