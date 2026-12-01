# STM32G474 四开关 Buck-Boost 超级电容控制器（PCMC）

面向 RoboMaster 地面机器人的双向超级电容功率控制固件，基于 **STM32G474**、272 kHz HRTIM 与峰值电流模式控制（PCMC），支持裁判系统缓冲能量外环、多板卡 96 位 UID 自动识别与双规格电容组适配。

## 核心特性

- **四开关三模式 PCMC 控制**：272 kHz 开关频率，68 kHz 软件控制环运行在零等待 `CCMRAM`，支持 Buck / 准直通 Buck-Boost / Boost 无缝迟滞切换。
- **双向功率环 + 裁判缓冲能量外环**：充电 / 放电双向 PI 锁总输入功率；结合 10 Hz 裁判缓冲能量 Z 动态调节输入功率上限（`PCMC/Buffer_Loop.c`）。
- **多板卡 / 多电容组自动配置**：通过 STM32G474 96 位芯片 UID 查表自动加载单板 ADC 标定系数、DAC 零偏、动态硬件过压阈值（ADC2 AWD1）与 CAN 参数，同一固件可通烧 **9S1P 60 F（24.3 V）** 与 **7S3P 25 F（18.9 V）** 两套电容组。
- **底盘功率损耗补偿与能量估算**：1 kHz 计算变换器损耗补偿（使回传 `P_Chassis` 贴近电机真实功率）、母线侧可用放电功率 `P_avail`（含满流 ESR 压降）、母线侧可用能量 `E (J)`，以及容量 `C` / `ESR` 在线辨识（`PCMC/Pwr_Est.c`）。
- **分级保护与独立蜂鸣器告警**：硬件 HRTIM FLT1~5、电容短路、电容组断连检测、输入过/欠压分级自动恢复，以及四级高辨识度蜂鸣器音效（`PCMC/Buzzer.c`）。
- **经典 CAN 通信（协议 v1.1）**：1 Mbps 标准帧，主控下发 **`0x666`**、超电回传 **`0x233`**，具备 500 ms 断联回退 45 W 保底、100 ms Bus-Off 自恢复与边沿触发清故障。

## 目录结构

```text
├── PCMC/                  # 核心控制与应用层代码
│   ├── Board_Config.h/.c  # 96 位 UID 多板卡配置表、电容组规格与损耗系数
│   ├── Power_Function.h/.c# ADC 采样标定、PCMC 斜坡前馈、三模式 HRTIM 控制
│   ├── Power_Limit.h/.c   # 双向 PI 输入功率限制环与母线过/欠压降额
│   ├── Buffer_Loop.h/.c   # 裁判系统缓冲能量外环
│   ├── Cap_Protect.h/.c   # 电容 OCV/低电量降额、短路保护、断连检测
│   ├── Pwr_Est.h/.c       # 损耗补偿、P_avail / E 估算、C/ESR 在线辨识与标定窗口
│   ├── Can_Comm.h/.c      # FDCAN2 协议 v1.1 收发与断联/Bus-Off 保护
│   ├── Buzzer.h/.c        # TIM3 无源蜂鸣器四级非阻塞音效状态机
│   ├── PID.h/.c           # 增量式 PID（CCMRAM）
│   └── User_Task.h/.c     # 68 kHz 控制中断与 1 kHz 状态机调度
├── Core/                  # STM32CubeMX 生成的外设初始化与中断入口
├── Drivers/               # STM32G4 HAL 驱动与 CMSIS
├── Middlewares/           # CMSIS-DSP
├── Doc/                   # 协议手册、功率标定指南与拟合脚本
│   ├── 超电CAN通信协议手册.md
│   ├── 超电功率标定流程.md
│   └── fit_loss.py
├── cmake/                 # ARM GCC 工具链配置
├── CMakeLists.txt
├── CMakePresets.json
└── PCMC_G474.ioc          # STM32CubeMX 工程文件
```

## 编译方式

项目使用 CMake + Ninja + ARM GCC（推荐 STM32Cube 自带 `gnu-tools-for-stm32 13.3.1`）：

```powershell
cmake --preset Debug
cmake --build build/Debug
```

编译产物输出至 `build/Debug/PCMC_G474.elf`。

## 配套文档

- **电控联调必读**：[Doc/超电CAN通信协议手册.md](Doc/超电CAN通信协议手册.md)（协议 v1.1，含帧格式、状态字、解析 C 示例与联调检查表）
- **台架损耗标定**：[Doc/超电功率标定流程.md](Doc/超电功率标定流程.md) 与 [Doc/fit_loss.py](Doc/fit_loss.py)

## 新板接入步骤

1. 烧录固件上电（未注册新板会自动进入安全禁启状态 `FAULT_UID_UNREG = 7`，ADC 采样照常运行）。
2. 在调试器 Watch 中读取 `mcu_uid[0..2]` 与 5 路长平均码值 `raw_long[0..4]`。
3. 在 `PCMC/Board_Config.c` 的 `board_table[]` 追加一项，填入 UID、标定系数 `cal[5]` 与配套电容组型号（`CAP_PACK_9S60F` 或 `CAP_PACK_7S3P25F`）。
4. 如需精确回传底盘电机功率，按 `Doc/超电功率标定流程.md` 标定 `.loss` 系数并置 `valid = 1U`。

## 常用调试器在线变量

| 变量 | 用途 |
| :--- | :--- |
| `auto_start_en` | `1` 上车自动自检启波（默认）；`0` 改为手动写 `Dac_start = 1` 启波 |
| `cal_force_standby` | `1` 无故障平滑停波（标定 A/B 切换用）；`0` 自动恢复运行 |
| `cap_guard_en` | `1` 接真电容组（启用 3 V 启波与断连保护）；`0` 纯电子负载台架测试 |
| `buzzer_en` / `buzzer_pwr_tone_en` | 总静音开关 / 充放电切换音开关（实车默认关闭切换音） |
| `buzzer_test_tone` | 写入 `1~15` 立即试听对应级别蜂鸣器音效并自动清零 |
