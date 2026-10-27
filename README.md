# STM32 I2C 四路电机控制与串口遥测

STM32F103C8T6 通过软件 I2C 与四路编码器电机驱动板通信，使用驱动板内部速度闭环。固件每约 20 ms 读取四轮累计编码器值和 MPU6050 数据，经 USART2 上传到 ROS2 主机；USART2 同时接收上位机下发的四轮速度命令。没有有效命令或通信超时后，底盘保持零速。

## 工程入口

- Keil 工程：`STM32/Project/32ctl.uvprojx`
- 主程序和采样周期：`STM32/USER/main.c`
- 遥测组帧：`STM32/USER/Components/telemetry/`
- 下行速度帧解析和超时停车：`STM32/USER/Components/speed_command/`
- 驱动板协议：`STM32/USER/Components/motor_4ch/`
- MPU6050 驱动：`STM32/USER/Components/imu/`
- USART1/USART2：`STM32/USER/Components/y_usart/`
- 软件 I2C：`STM32/USER/Components/soft_i2c/`

使用 Keil MDK、ARM Compiler 5 和 STM32F1 设备支持包打开并构建工程；芯片、Flash 和调试器配置应与实际硬件一致。编译产物输出到 `STM32/OUT/`，不纳入版本管理。

## 接线和通道

| 项目 | 配置 |
| --- | --- |
| 驱动板 I2C SCL/SDA | PB6 / PB7 |
| 驱动板 7 位地址 | `0x51` |
| MPU6050 I2C SCL/SDA | PB10 / PB11 |
| MPU6050 AD0 | PA15，低电平，7 位地址 `0x68` |
| 调试串口 USART1 | PA9 TX / PA10 RX，115200 8N1 |
| 遥测串口 USART2 | PA2 TX / PA3 RX，115200 8N1 |
| A / B / C / D | 左前 / 右前 / 左后 / 右后 |

USART2 TX 连接 3.3 V TTL 串口桥接板的 RX，USART2 RX 连接桥接板的 TX，双方共地。USART1 保留给 `printf` 调试，不要将文本日志混入 USART2 的二进制数据流。

## 当前运行流程

启动后初始化两个串口和驱动板，先向驱动板写入零速，再初始化 MPU6050。USART2 接收中断将字节放入环形缓冲；主循环校验 17 字节速度帧并写入驱动板。若 300 ms 没有成功写入新的有效命令，固件发送零速，并在写入失败时重试。主循环还用 SysTick 毫秒计数安排约 50 Hz 的采样：读取四轮累计计数、读取 IMU 原始数据、编码固定 44 字节遥测帧，再由 USART2 发送中断输出。传感器失败会在帧内清除对应的有效位。

自定义 `pid/` 和 `motor_control/` 模块保留在工程里，但当前运行流程不调用它们。驱动板内部负责速度闭环。底盘里程计模块尚未周期更新；ROS2 桥接节点可用上传的累计编码器计数与时间戳计算 `/odom/unfiltered`。

串口帧字段、字节序、CRC、轮速范围和超时时间见 [桥接协议](docs/telemetry-protocol.md)。ROS2 上位机桥接节点尚未实现。原有 CMSIS 和标准外设库的版权及许可声明保留在对应文件中。
