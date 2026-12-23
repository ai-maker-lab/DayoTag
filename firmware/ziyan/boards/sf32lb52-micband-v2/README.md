# Micband SF32LB52 custom board v2（墨水屏版）

对应硬件 SCH_v2.0, SF32LB525UC6 不变. 两块板各有独立目录, 只有 V2 的 [Kconfig.board](Kconfig.board) 定义 `MICBAND_HW_V2`.

## 引脚总表（与 v1 的差异加粗）

| 功能 | 引脚 | 说明 |
|---|---|---|
| **BATT_CHRG** | **PA05** | LGS4056HDA CHRG，开漏低=充电中，板上 10k 上拉 |
| **BATT_DONE** | **PA06** | LGS4056HDA DONE，开漏低=充满 |
| **PDM1_CLK** | **PA07** | 双麦共线时钟（标准模式 1.0–4.8MHz，典型 2.4MHz） |
| **PDM1_DATA** | **PA08** | 主麦=左声道（L/R 接地），降噪麦=右声道（L/R 接 VDD） |
| NOR (MPI2) | PA12–PA17 | 同 v1；PA13/PA17 兼作启动介质选择 |
| UART1 调试 | PA18/PA19 | 同 v1；**v2 经 Type-C 的 D+/D- 出板**（也有 U9 调试座） |
| **保留马达** | **PA20** | 振动马达 PWM 预留，未贴装，置模拟 |
| SD NAND (SPI1) | PA24/25/28/29 | 同 v1（MKDV1GCL，SPI 模式） |
| **I2C1 IMU** | **PA30/PA31/PA32** | LSM6DS3TR-C 0x6a：SDA/SCL/INT（v1 是 31/32/33） |
| **BUZZER_CTL** | **PA33** | GPTIM2_CH1 PWM 4kHz → NMOS → 蜂鸣器；R18 100k 下拉 |
| 电源键 | PA34 | 同 v1（AON pin10，上升沿唤醒） |
| **USB PHY** | **PA35/36 悬空** | v2 无 USB 通信；D+/D- 已改接 UART1 |
| **EPD SPI2** | **PA37/39/40** | SDA(SPI2_DIO)/SCL(SPI2_CLK)/CS(SPI2_CS)，四线 SPI（BS1 接地） |
| **EPD 控制** | **PA38/41/42** | DC / RES / BUSY（GPIO，方向由 EPD 驱动配置） |

屏：GDEH0154E01，1.54" 240×240，E Ink Spectra 6 六色，24pin FPC，
升压电路由屏侧 GDR 自举，MCU 只管 SPI + BUSY。工作温度 0–50°C。

## 与 v1 的关键行为差异（固件视角）

- **片内 PMU 充电器整套失效**：芯片 VBUS 引脚悬空。充电参数硬件化
  （R16=3k ≈ 400mA，NTC 由充电 IC 处理）。固件只读 PA05/PA06。
  `micband_sf32_charger_v2.c` 以同一套 platform API 顶替 v1 的
  `micband_sf32_charger.c`（按 `MICBAND_HW_V2` 二选一编译）。
- [充电状态](../../src/micband_sf32_charger_v2.c) 由 CHRG 和 DONE 判断. 两脚同时为低时忽略该次读数. 电源策略和 App 上报使用 1500 ms 消抖, 屏幕角标单独使用 250 ms 消抖. 插电时上报的 400 mA 是硬件设定值.
- PA05/06 不能唤醒设备. 低电休眠等插电时, 固件用 `.plugpoll` 记录预计唤醒时间, 默认每 10 分钟检查一次. 时间匹配且未检测到充电时回睡, 此时若测得电压低于 3000 mV 则停止轮询. 充电保持超时且判定充电无效时也会停止轮询. 停轮后仍可硬件充电, 需按键开机.
- [定时关机](../../docs/phone-local-time.md) 单独保存 `.nightwake`, 使用一次 RTC 唤醒. 期间插电不会提前唤醒 V2.
- 当前版本只采集左声道（主麦）16kHz 单声道，下游 VAD/降噪/Opus/spans 契约不变。
  增益经 `AUDIO_CTL_SETVOLUME`（dB）设置，替代 v1 的 `g_adc_volume`。
  双麦降噪（右声道降噪麦）为后续工作，本版只采主麦。
- [显示](../../src/micband_sf32_epd.c) 将 240x240 RGB565 底图量化为六色 4bpp 后整刷. [状态更新](../../src/micband_epd_fast_ui.inc) 使用独立波形更新充电角标, `W` 和普通设备号. 波形由[参数](../../src/micband_epd_fast_wave_params.h)在固件里[算出](../../src/micband_epd_fast_wave.h), 每条轨迹在正负两个电压上的帧数相等; 参数和设计说明在 [epd_fast_wave.py](../../scripts/epd_fast_wave.py). 这套波形尚未在真屏上验证. 仅更新状态时若底图未知或不匹配, 不触发整刷. 休眠前驱动发送深睡命令并将引脚置为模拟模式.
- 未绑定且请求显示编号时, 四位编号与蓝牙名称一致才绘制二维码. 码区在量化后恢复为纯黑白, 四周留白, 编号移到码下方. 显示或撤下二维码时可能整刷, 不在码上叠加局刷编号. 六位配对码优先. 普通断连不会请求二维码, 屏幕残影不能证明可配对.
- **VDD33_VOUT1（LDO2）无条件开启**：v2 此轨同时喂 NOR 与墨水屏；
  v1 以 BSP_USING_LCD 为门槛的写法在 v2 会把 NOR 供电一起丢掉。

## 调试要点

当前 [HCPU 配置](hcpu/board.conf) 关闭了 FinSH.

1. 通过 PA05/PA06 检查充电状态, 通过 PA33 检查蜂鸣器.
2. 核对 PDM 左声道和增益. 设备仅在完成绑定或启动时确认已有有效绑定后采集.
3. 检查 EPD 清屏和色条. 通用序列已替换为 JD7601 序列, 见驱动的 `epd_send_init_seq`.
4. 整机休眠漏电复查时注意 EPD/PDM 的睡前关断点.

## 启动保护

- 当前 [bootguard](../../bootguard/micband_boot_guard.inc) 在 V2 连续第 3 次启动未清计数时直接清零并休眠, 等待 PA34 按键唤醒. 这条路径不读取片内 VBUS, 也不启动充电轮询.
