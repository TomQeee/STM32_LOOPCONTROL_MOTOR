# G431_FOC — STM32G431 + SimpleFOC Mini V2 电机速度闭环

基于 **STM32G431CBT6 + SimpleFOC Mini V2 驱动板 + 2804 云台电机 + AS5600 编码器** 的
**速度闭环**工程。当前实现为**电压模式 V/F 正弦换向**（尚无电流环）：速度 PI 输出 q 轴
电压，结合 AS5600 反馈角度做正弦调制。

> 本工程从旧的 **STM32F103C8T6 + SimpleFOC v1** 平台迁移而来（旧版因为驱动板无法电流采样而升级）。
> 旧版工程为本地同目录下的 `FOC_OpenLoop/`，不在本仓库内。

---

## 1. 硬件

### 1.1 物料清单（BOM）

| 部件 | 型号 | 说明 |
|---|---|---|
| 主控板 | 光子 MINI-STM32G431CBT6 | LQFP48，170 MHz，Cortex-M4F（带 FPU） |
| 驱动板 | SimpleFOC Mini V2 | TI DRV8316CTRGFR，低边三电阻电流采样 |
| 电机 | 2804 无刷云台电机 | 12N14P（7 对极），12 V |
| 编码器 | AS5600 | 磁编码器，I2C（7 位地址 0x36） |
| 电源 | 12 V 直流 | 只给驱动板 VM 供电 |
| 调试器 | ST-Link V2 | SWD 下载 |
| USB 转串口 | CH340 | 调试 / 命令 / 波形输出 |

### 1.2 引脚连接

| 功能 | SimpleFOC Mini V2 信号 | STM32G431 引脚 | 外设 |
|---|---|---|---|
| 三相 PWM A | INHA | PA8 | TIM1_CH1 |
| 三相 PWM B | INHB | PA9 | TIM1_CH2 |
| 三相 PWM C | INHC | PA10 | TIM1_CH3 |
| 驱动使能 | EN（nSLEEP） | PB0 | GPIO 输出（高电平使能） |
| 电流采样 A | SOA | PA0 | ADC1_IN1（预留，未使用） |
| 电流采样 B | SOB | PA1 | ADC1_IN2（预留，未使用） |
| 电流采样 C | SOC | PA2 | ADC1_IN3（预留，未使用） |
| 编码器 SCL | SCL | PA15 | I2C1_SCL（100 kHz） |
| 编码器 SDA | SDA | PB7 | I2C1_SDA |
| 调试串口 TX | — | PB10 | USART3_TX（接 CH340 的 RXD） |
| 调试串口 RX | — | PB11 | USART3_RX（接 CH340 的 TXD） |
| 下载调试 | — | PA13 / PA14 | SWDIO / SWCLK |

**串口交叉接**：CH340 `TXD → PB11`、`RXD → PB10`、`GND → GND`，电平选择 **3.3 V**。

### 1.3 接线安全（务必）

1. **必须共地**：G431 GND ↔ SimpleFOC GND ↔ 12 V 电源 GND，三点共地。
2. **12 V 只接驱动板 VM**，严禁接到 G431（G431 是 3.3 V / 5 V 逻辑，12 V 会烧）。
3. 驱动逻辑供电（3.3 V）由 G431 板提供。
4. 上电时 EN 保持低（驱动禁用），程序跑起来确认无误后再拉高。

---

## 2. 软件环境

| 工具 | 说明 |
|---|---|
| STM32CubeMX | 生成 HAL 工程（`G431_FOC.ioc`） |
| Keil MDK-ARM V5 | 编译 / 下载，需安装 `Keil.STM32G4xx_DFP` Pack |
| STM32G4 HAL 库 | CubeMX 自动生成 |
| MicroLIB | Keil 里 `Options for Target → Target` 勾选，用于 printf 重定向 |
| 串口工具 | 任意串口助手，或 **Serial Studio** 画波形 |

---

## 3. 工程配置

| 项 | 配置 |
|---|---|
| 系统时钟 | HSI16 → PLL `/4 ×85 /2` = **170 MHz**（不依赖外部晶振） |
| TIM1 | 中心对齐 PWM，PSC=0，ARR=3399 → **25 kHz** 三相 PWM |
| TIM7 | PSC=169，ARR=999 → **1 kHz** 控制环中断 |
| USART3 | 115200 8N1（调试 / 命令 / 波形） |
| I2C1 | 100 kHz（AS5600 编码器） |
| ADC1 | PA0/PA1/PA2 已接线，但**尚未配置使用**（留给电流环） |

---

## 4. 功能与代码结构

### 4.1 当前实现

- [x] 开环电压旋转
- [x] AS5600 编码器读取（I2C，多圈连续角度解算）
- [x] 速度闭环（PI + 电压模式正弦换向）
- [x] 串口命令（R / T / S / C / H）
- [x] Serial Studio CSV 波形输出
- [ ] 电流采样读取
- [ ] FOC 电流环（Iq/Id）
- [ ] 完整 FOC（Clarke/Park/SVPWM）

### 4.2 控制架构

- **主循环**：每 2 ms 轮询 AS5600（更新连续角度）、每 20 ms 输出 CSV 波形、处理标定命令。
- **TIM7 中断（1 kHz）**：每 2 ms 由角度差计算速度（低通滤波），速度 PI 输出 q 轴电压，做正弦换向。

### 4.3 串口命令

| 命令 | 示例 | 说明 |
|---|---|---|
| `H` | `H` | 握手测试 |
| `R` | `R5` | 启动电机，目标 5 rad/s |
| `T` | `T3` | 运行中调速到 3 rad/s |
| `S` | `S` | 安全停机（禁能） |
| `C` | `C` | 标定编码器零位角（打印两个方向的零位值） |

### 4.4 波形查看（Serial Studio）

串口以 CSV 格式输出，每行 `实际速度,目标速度`；开机发一次标题帧 `/*speed,target*/`。
Serial Studio 里选对应 COM 口 + 115200 即可画出两条曲线（speed / target）。

---

## 5. 关键参数

### 5.1 电机参数（2804，规格书 A0 版）

| 参数 | 值 |
|---|---|
| 极数 / 极对数 | 12N14P / **7 对极** |
| 相电阻 Rs | 5.1 Ω |
| KV / Ke / Kt | 220 RPM/V，Ke = Kt = 0.0434 V/(rad/s) = 0.0434 Nm/A |
| 电感 Ls | 2.8 mH（线）/ 0.86 mH（相） |
| 磁链 | 0.0035 Wb |
| 电流 | 额定 0.5 A / 峰值 2 A |
| 电压 / 扭矩 | 7.4 ~ 16 V（12 V 额定），额定扭矩 0.03 Nm |

### 5.2 电流采样（SimpleFOC Mini V2，后续电流环用）

- 低边三电阻采样，经 DRV8316 内部运放从 **SOA / SOB / SOC** 输出。
- 增益 **0.15 V/A**，偏置 **VDD/2 = 1.65 V**，输出 0 ~ 3.3 V，量程 **±11 A**。
- 换算：`I(A) = (V_adc − 1.65) / 0.15`，校验：`Ia + Ib + Ic = 0`。

### 5.3 控制参数（`main.c` 中）

| 参数 | 值 | 说明 |
|---|---|---|
| `POLE_PAIRS` | 7 | 极对数 |
| `VOLTAGE_SUPPLY` | 12.0 | 母线电压 V |
| `VOLTAGE_LIMIT` | 8.0 | 速度环输出电压限幅 V |
| `SPEED_KP` / `SPEED_KI` | 0.1 / 1.0 | 速度环 PI |
| `SPEED_FILTER_ALPHA` | 0.02 | 速度低通滤波系数 |
| `g_zero_electric_angle` | 0.8191 | 编码器零位电角（**需按自己硬件标定**） |
| `g_sensor_direction` | -1 | 编码器方向（**需按自己硬件标定**） |

> ⚠️ `g_zero_electric_angle` 与 `g_sensor_direction` 和「编码器安装朝向 + 三相接线顺序」有关，
> **更换硬件后必须用 `C` 命令重新标定**，不能直接照抄本工程的值。

---

## 6. 编译烧录

1. （可选）用 STM32CubeMX 打开 `G431_FOC.ioc`，`GENERATE CODE`。
2. 用 Keil 打开 `MDK-ARM/G431_FOC.uvprojx`。
3. `Options for Target → Target` 勾选 **Use MicroLIB**。
4. `Options for Target → Debug` 选 **ST-Link Debugger**（SWD）。
5. Build（F7）→ Download（F8）。

---

## 7. 目录结构

```
G431_FOC/
├── Core/
│   ├── Inc/            # 头文件：main.h、as5600.h、stm32g4xx_*.h
│   └── Src/            # 源码：main.c、as5600.c、stm32g4xx_*.c
├── Drivers/            # STM32G4 HAL + CMSIS（CubeMX 生成）
├── MDK-ARM/            # Keil 工程文件
├── G431_FOC.ioc        # CubeMX 工程
└── README.md
```

---

## 8. 后续计划（TODO）

1. 配置 ADC1 + 读回三路电流（SOA/SOB/SOC），实现软件过流保护。
2. 移植 FOC 电流环（Clarke/Park + Iq/Id 双 PI + SVPWM）。
3. 速度环 + 电流环级联，完成完整 FOC。

## 9. 参考资料

- SimpleFOC Mini V2 说明文档（DRV8316 电流采样公式等）
- 2804 电机规格书 A0 版
- 旧 F103 版本工程（本地 `FOC_OpenLoop/`，速度闭环 V/F 驱动）
