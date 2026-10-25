# STM32 I2C 四路电机控制

通过 STM32 软件 I2C 与四路编码器电机驱动板通信，在主控端实现 PID 速度闭环。

## 工程入口

- Keil 工程：`STM32/Project/32ctl.uvprojx`
- 主程序：`STM32/USER/main.c`
- PID 算法：`STM32/USER/Components/pid/`
- 四路控制：`STM32/USER/Components/motor_control/`
- 驱动板协议：`STM32/USER/Components/motor_4ch/`
- 软件 I2C：`STM32/USER/Components/soft_i2c/`

使用 Keil MDK、ARM Compiler 5 和 STM32F1 设备支持包打开并构建工程；芯片、Flash 和调试器配置应与实际硬件一致。编译产物输出到 `STM32/OUT/`，不纳入版本管理。

## 接线和通道

| 项目 | 配置 |
| --- | --- |
| I2C SCL | PB6 |
| I2C SDA | PB7 |
| 驱动板 7 位地址 | `0x51` |
| 调试串口 | UART1，115200 波特率 |
| A / B / C / D | 左前 / 右前 / 左后 / 右后 |

## ATK-MPU6050 第一阶段测试

当前 `main.c` 的 `IMU_RAW_TEST` 默认为 `1`，只运行 ATK-MPU6050 V1.1 原始数据测试，不发送电机控制命令。

| 项目 | 配置 |
| --- | --- |
| MPU6050 SCL | PB10 |
| MPU6050 SDA | PB11 |
| MPU6050 AD0 | PA15，拉低后地址为 `0x68` |
| MPU6050 INT | 第一阶段不连接 |
| 串口输出 | 加速度 X/Y/Z、陀螺仪 X/Y/Z、温度（7 个逗号分隔数字） |

电机驱动板仍使用 PB6/PB7，不能把两组信号线混接。MPU 的 SDA/SCL 需要上拉，模块没有上拉时应外接约 4.7 kΩ 电阻到 3.3 V。第一阶段确认 `WHO_AM_I=0x68` 后，再观察静止时加速度和陀螺仪原始值。

## 控制流程

周期读取驱动板的 20 ms 编码器增量，将目标值和反馈传入 `PID_Update()`，再将输出限幅、取整，通过 `Motor_SetPWM()` 发送至驱动板。自定义 PID 的目标单位是编码器计数/20 ms，不是 m/s。

当前代码仍处于调试和调参阶段，`main.c` 启动后会设置目标并使能电机。上电前请确认目标值、接线与方向。初始化及 PWM 后的通信间隔按实机测试保留；实时串口打印会影响控制周期，需要在调参时关注。

此仓库仅包含驱动电机历程，不包含旁边的回读数据历程。原有 CMSIS 和标准外设库的版权及许可声明保留在对应文件中。
