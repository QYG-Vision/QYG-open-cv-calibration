# 哨兵电控反馈协议

标定程序只接收反馈。布局与主工程 rm_serial_driver 的 sentry_protocol.hpp、
sentry_protocol.cpp 和 feedback_pose_timing.hpp 对齐。
默认设备 /dev/ttyVISION0，921600 波特。每帧 45 字节，多字节字段采用大端序。

| 字节偏移 | 类型 | 含义 |
|---|---|---|
| 0 | uint8 | 帧头 0xFE |
| 1 | uint8 | 模式 0～5 |
| 2～5 | float32 | roll，rad |
| 6～9 | float32 | pitch，rad，向下为正 |
| 10～13 | float32 | 大 yaw，rad |
| 14～17 | float32 | 小 yaw，rad，标定使用此值 |
| 18～21 | float32 | 弹速，m/s |
| 22～25 | uint32 | 姿态采样时刻，微秒计数，旧固件可选毫秒 |
| 26～29 | float32 | 小 yaw 角速度，rad/s |
| 30～33 | float32 | pitch 角速度，rad/s |
| 34 | uint8 | 姿态年龄，高位表示支持，低七位为毫秒 |
| 35～36 | uint16 | 枪管热量 |
| 37～38 | uint16 | 热量上限 |
| 39～40 | uint16 | 冷却值 |
| 41 | uint8 | bit 0 热量有效，bit 1 弹速有效，bit 2 裁判在线，高五位为零 |
| 42～43 | uint16 | 热量年龄，ms，0xFFFF 表示未知 |
| 44 | uint8 | 帧尾 0x0D |

## 接收与对时

解析器按固定间隔搜索帧头和帧尾，检查模式、裁判保留位和全部七个浮点数的有限性。
没有 CRC。错误候选从下一字节重新同步。偏移 34 处为 0xFF 时消费整帧并跳过姿态。
年龄功能未启用时仍可使用姿态。裁判数据失效不影响有效姿态。

姿态按 Rz(小 yaw) × Ry(pitch) × Rx(roll) 组成，直接使用弧度。
启用 `Serial.use_mcu_timestamp` 时，`Serial.mcu_timestamp_unit` 选 `us`（微秒）或 `ms`（毫秒），旧配置缺项按毫秒读取。
先按原始 uint32 相减，微秒计数每 4294.967296 秒回绕，0 有效。同批按采样间隔回推，映射到主机单调时钟，已入队的姿态时间保持不变。重复或非递增时间不入队，同步偏差超过 200 ms 时清空异常段。
不再扣减姿态年龄。关闭时使用主机接收时间。查询时刻为图像时间加
Serial.timeshift_cam_imu（秒），相邻四元数用 SLERP 插值。
手眼采集和验证缺少有效插值时跳过该图像。时间偏移标定和独立验证流程见 [README](../README.md)。
