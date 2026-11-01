# STM32 I2C 四路电机控制与串口遥测

STM32F103C8T6 通过软件 I2C 与四路编码器电机驱动板通信，使用驱动板内部速度闭环。固件每约 20 ms 读取四轮累计编码器值和 MPU6050 数据，经 USART2 上传到 ROS2 主机；USART2 同时接收由 ROS2 `/cmd_vel` 的 `linear.x`（m/s）、`angular.z`（rad/s）编码而来的底盘速度命令，再解算四轮速度。没有有效命令或通信超时后，底盘保持零速。

## 工程入口

- Keil 工程：`STM32/Project/32ctl.uvprojx`
- 主程序和采样周期：`STM32/USER/main.c`
- 遥测组帧：`STM32/USER/Components/telemetry/`
- 编码器速度与里程计计算：`STM32/USER/Components/base_control/`
- 下行速度帧解析与最近命令缓存：`STM32/USER/Components/cmd_vel_receiver/`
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

启动后初始化两个串口和驱动板，先向驱动板写入零速，再初始化 MPU6050。USART2 接收中断将字节放入环形缓冲；`cmd_vel_receiver` 只校验 13 字节底盘速度帧并保存最近的有效命令及接收时间。主循环将命令交给 `base_control`，由 `BaseControl_Update()` 判断超时、解算左右轮速度、写入驱动板或停车。命令接收后超过 300 ms 未更新时，固件发送零速，并在写入失败时每约 50 ms 重试。主循环还用 SysTick 毫秒计数安排约 50 Hz 的采样：读取一次四轮累计计数，交给 `BaseControl_Update()` 计算轮速与里程计，再读取 IMU 原始数据、编码固定 52 字节遥测帧，由 USART2 发送中断输出。遥测帧包含 odom 位姿、底盘速度和 IMU 原始数据，编码器累计值只在下位机内部使用。传感器失败会在帧内清除对应的有效位。

实际左右轮距尚未测量，[底盘参数](STM32/USER/chassis_config.h) 中的 `CHASSIS_WHEEL_TRACK_MM` 暂为 0。当前只接受 `angular.z = 0` 的直行命令；测量轮距并更新参数后才能执行转向命令。各轮方向系数也应在车轮离地时确认。

自定义 `pid/` 和 `motor_control/` 模块保留在工程里，但当前运行流程不调用它们。驱动板内部负责速度闭环。`BaseControl_Update()` 已按实际采样间隔差分四轮累计计数，计算底盘速度并积分里程计。轮径、轮距、各轮每圈计数和编码器正方向需要在 [底盘参数](STM32/USER/chassis_config.h) 中标定；当前尺寸与计数设为 0，因此 odom 位姿和速度的有效位保持为 0，原始编码器和 IMU 仍正常上传。上位机应先检查遥测帧 bit4，再使用 odom 字段。

串口帧字段、字节序、CRC、轮速范围和超时时间见 [桥接协议](docs/telemetry-protocol.md)。ROS2 上位机桥接节点尚未实现。原有 CMSIS 和标准外设库的版权及许可声明保留在对应文件中。
