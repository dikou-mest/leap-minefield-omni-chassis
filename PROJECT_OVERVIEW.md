# CYT4BB 三轮全向智能小车控制系统工程概述

## 1. 项目简介 (Project Overview)

本项目是基于英飞凌（Infineon）**Traveo™ II CYT4BB7 (双核 ARM Cortex-M7)** 汽车级微控制器开发的高性能**三轮全向移动智能小车控制系统**。
系统面向智能车竞赛（如“越过雷区”全向组）或全向移动机器人科研底盘设计，集成了全向运动学解算、多闭环串级 PID 控制、IMU 航向角融合、CAN-FD 高速通信、SPI TFT 屏幕人机交互与自检测试框架。

- **主控芯片**：Infineon CYT4BB7 (Traveo II Body High 4M)
- **开发环境**：IAR Embedded Workbench for ARM 9.40.1
- **软件基础**：逐飞科技开源底层库（SEEKFREE）+ Infineon 官方驱动 SDK (tviibh4m)
- **核心架构**：以 `cm7_0` 为主运动控制核，`cm7_1` 作为辅助/预留核

---

## 2. 硬件规格与参数配置 (Hardware Specs & Parameters)

| 参数项 | 参数值 | 说明 |
| :--- | :--- | :--- |
| **底盘构型** | 3 轮全向轮 (120° 互成角度布局) | 支持 $X$ 轴平移、$Y$ 轴平移与自转复合运动 |
| **轮体半径 ($r$)** | 29.0 mm (`WHEEL_R`) | 全向轮轮毂外径 |
| **底盘中心到轮距 ($L$)** | 140.0 mm (`WHEEL_L`) | 底盘中心至全向轮接触点的几何回转半径 |
| **最大线速度** | 900.0 mm/s (`OVERALL_MAX_SPEED`) | 全局速度限幅，单轮物理上限 2000.0 mm/s |
| **CAN 通信波特率** | 500 kbps (`CAN_BAUDRATE`) | CAN-FD 模式，外设时钟 HFCLK2 = 80 MHz |
| **主控制周期** | 5 ms (200 Hz, `PIT_TIMER`) | 编码器采集、姿态解算、PID 控制周期 |
| **系统心跳周期** | 1 ms (1000 Hz, `PIT_CH18`) | 系统 Tick 计时、CAN 响应与通信超时判定 |
| **供电电压下限** | 14.8 V (`BATTERY_VOLTAG_MIN`) | 4S 锂电池欠压声光报警保护阈值 |

---

## 3. 软件分层架构 (Software Architecture)

系统遵循模块化分层设计原则，自底向上分为底层 SDK、硬件抽象层（HAL）、中间件算法层（Middleware）以及应用层（Application）：

```
┌─────────────────────────────────────────────────────────────┐
│                    Application Layer                        │
│   app_system (系统状态机)   │   debug (模块化单元测试框架)     │
├─────────────────────────────────────────────────────────────┤
│                    Middleware Layer                         │
│   mw_kinematics (全向运动学) │   mw_pid (多环串级PID)        │
│   mw_attitude (IMU姿态融合) │   mw_motion (运动调度与巡航)   │
│   mw_interrupt (定时中断管理)│   mw_queue (数据滤波队列)     │
├─────────────────────────────────────────────────────────────┤
│                 Hardware Abstraction Layer (HAL)            │
│   hal_motor   │  hal_encoder │  hal_can    │  hal_attitude  │
│   hal_display │  hal_flash   │  hal_ble    │  hal_gpio/adc  │
├─────────────────────────────────────────────────────────────┤
│                BSP & Drivers / Infineon SDK                 │
│   zf_common   │  zf_driver   │  zf_device  │  sdk/tviibh4m  │
└─────────────────────────────────────────────────────────────┘
```

---

## 4. 关键算法与核心控制流 (Algorithms & Control Flow)

### 4.1 三轮全向运动学解算 (`mw_kinematics`)

底盘采用经典 120° 正三角形三全向轮结构（左轮 L、右轮 R、后轮 B）。

1. **逆运动学（Inverse Kinematics）**：
   给定车体目标速度 $(v_x, v_y, \omega)$，解算三轮目标线速度：
   $$\begin{cases} v_L = -v_x \cdot \sin(30^\circ) + v_y \cdot \cos(30^\circ) + L \cdot \omega = -0.5 v_x + \frac{\sqrt{3}}{2} v_y + L \cdot \omega \\ v_R = -v_x \cdot \sin(30^\circ) - v_y \cdot \cos(30^\circ) + L \cdot \omega = -0.5 v_x - \frac{\sqrt{3}}{2} v_y + L \cdot \omega \\ v_B = v_x + L \cdot \omega \end{cases}$$
2. **正运动学与里程计（Forward Kinematics & Odometry）**：
   由三轮编码器反馈线速度 $(v_L, v_R, v_B)$，逆推车体瞬时速度与角速度，并在 5ms 定时中断中进行全局坐标推算 $(x_{curr}, y_{curr}, \theta_{curr})$。

### 4.2 多闭环控制体系 (`mw_pid` & `mw_motion`)

- **单轮速度环**：三路独立增量式 PID，结合前馈增益系数（$K_{ff} = 2.50$）与死区补偿，快速响应轮速指令。
- **航向角锁定环**：通过 IMU 高速积分获得车体航向角偏角 $\Delta\theta$，通过 PID 控制器输出自转纠偏角速度 $\omega_{corr}$，保证小车在平移中不产生自转漂移。
- **位置/轨迹闭环**：支持根据上位机目标或预设航点坐标差值进行位置 PID 调节，生成期望线速度向量。

### 4.3 定时调度机制 (`mw_interrupt`)

- **PIT_CH0 (5ms 中断)**：
  1. 采集三轮编码器读数并更新轮速；
  2. 读取 IMU 数据并通过四元数积分更新车体航向角 `current_angle`；
  3. 执行运动学解算与多环 PID 运算；
  4. 计算 PWM 输出并驱动三路电机。
- **PIT_CH18 (1ms 中断)**：
  1. 系统毫秒级 `sys_status.tick` 递增；
  2. 监控 CAN 通信超时（超时判定自动切换至巡航/急停保护）；
  3. 周期性上报小车状态数据。

---

## 5. 外设引脚与接口映射 (Pinout & Peripherals)

| 外设模块 | 引脚 / 资源标识 | 功能定义 |
| :--- | :--- | :--- |
| **左电机 (L)** | `TCPWM_CH53_P18_4` / `P18_0 (LIN_1)`, `P18_2 (LIN_2)` | PWM 驱动 + 方向控制 |
| **右电机 (R)** | `TCPWM_CH47_P20_3` / `P19_4 (RIN_1)`, `P20_1 (RIN_2)` | PWM 驱动 + 方向控制 |
| **后电机 (B)** | `TCPWM_CH31_P10_3` / `P09_1 (BIN_1)`, `P10_1 (BIN_2)` | PWM 驱动 + 方向控制 |
| **左编码器 (L)** | `TC_CH58_ENCODER` | 正交编码器测速 |
| **右编码器 (R)** | `TC_CH20_ENCODER` | 正交编码器测速 |
| **后编码器 (B)** | `TC_CH27_ENCODER` | 正交编码器测速 |
| **CAN 通信** | `CY_CANFD0_1` (`TX: P0_2`, `RX: P0_3`) | 500kbps CAN-FD 通信 |
| **姿态传感器 (IMU)** | SPI / I2C 接口 | 6/9 轴加速度计与陀螺仪 |
| **电压监测** | `ADC0_CH03_P06_3` (`POWER_ADC_CHANNEL`) | 动力电池分压检测 |
| **LED 状态指示** | `P11_1 (LED1)`, `P18_5 (LED2)`, `P23_4 (LED3)` | 系统运行与故障指示 |
| **蜂鸣器** | `P07_2` (`BUZZER_PIN`) | 低压与开机声效报警 |
| **人机交互** | 1.8 寸 SPI TFT 屏 + 6 独立按键 (`key_scanner`) | 状态监控与就地调参 |

---

## 6. 通信协议格式 (Communication Protocol)

### 6.1 CAN 指令帧格式

- **CAN ID: 0x100 (`CAN_MSG_ID_MOTION_CMD`)** —— 上位机 $\rightarrow$ 小车
  - 用于下发目标速度、目标航向角或目标移动距离/坐标。
- **CAN ID: 0x101 (`CAN_MSG_ID_CALLBACK_CMD`)** —— 小车 $\rightarrow$ 上位机
  - 用于周期性（400ms）回传小车实时姿态、当前轮速、坐标位置与系统状态。

### 6.2 蓝牙无线遥测 (`hal_ble`)

- 支持透传调试字符串与数据包，可在小车运行过程中使用上位机/手机蓝牙助手无线读取 PID 曲线与实时电压。

---

## 7. 调试与单元自检 (`debug.c`)

工程内置了完善的自检函数 `cyt4bb7_test(test_type type)`，支持在 `main_cm7_0.c` 中按需开启独立调试：

| 测试宏 | 测试对象 | 测试内容 |
| :--- | :--- | :--- |
| `TEST_MOTOR` | 直流电机 | 依次驱动 L/R/B 三电机旋转以确认转向与接线 |
| `TEST_ENCODER` | 编码器 | 串口打印三路编码器计数值与转速 |
| `L/R/B_TEST_RATE_PID` | 单轮 PID | 单独调试指定轮的速度闭环响应曲线 |
| `TEST_IMU` | 姿态传感器 | 实时输出角速度与航向角积分数据 |
| `TEST_ANGLE_PID` | 航向角闭环 | 调试小车站立/平移时的自转锁角性能 |
| `TEST_CAN` | CAN 通信 | 验证 CAN 报文收发及回环通讯状态 |
| `TEST_DISPLAY` / `TEST_FLASH` | 屏幕与存储 | 页面刷新测试与参数读写校验 |
