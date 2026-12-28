# QD 串口协议（标定工具当前使用）

标定工具直读电控回传的云台角度，用于手眼标定和手眼验证。当前使用 **24 字节大端
float32 定长帧**，对齐本工作区主工程的以下实现：

- `src/rm_hardware_driver/rm_serial_driver/include/rm_serial_driver/float_protocol.hpp`
  中的 `wire::encode_feedback()` / `wire::decode_feedback()`；
- `src/rm_hardware_driver/rm_serial_driver/src/serial_driver_node.cpp`
  中的 `setRPY(roll, pitch, yaw)` 姿态构造。

这是电控 → 视觉的**反馈帧**；主工程视觉 → 电控的指令帧虽然也是 24 字节，字段布局不同，
不能按指令帧布局解析反馈。修改线路协议时应同时更新两个工程。

## 链路参数

| 项目 | 值 |
| --- | --- |
| 串口设备 | `/dev/serial/by-id/usb-Echo_Echo_385533403134-if00`，与 Jetson 配置一致 |
| 配置项 | `config/calibration.yaml` → `Serial.port_name` / `Serial.baud_rate` |
| 波特率 | `921600`，8 数据位、无校验、1 停止位，无流控 |
| 字节序 | 所有 float32 和 uint32 字段均为**大端** |
| 浮点格式 | IEEE 754 binary32，直接物理值，不乘除 100 |

标定时应停止占用串口或相机的 `rm_serial_driver` / bringup。更换串口设备时修改
`Serial.port_name`；程序没有绑定某个硬件型号。

## 电控 → 视觉回传帧（24 字节）

下表偏移从 0 开始。

| 偏移 | 长度 | 字段 | 类型 | 说明 |
| ---: | ---: | --- | --- | --- |
| 0 | 1 | `header` | `uint8` | 固定 `0xA5` |
| 1 | 1 | `mode` | `uint8` | 模式 0～5 |
| 2 | 4 | `roll` | `float32` | rad，大端 |
| 6 | 4 | `pitch` | `float32` | rad，向下为正，大端 |
| 10 | 4 | `yaw` | `float32` | rad，向左为正，大端 |
| 14 | 4 | `bullet_speed` | `float32` | m/s，大端 |
| 18 | 4 | `mcu_timestamp` | `uint32` | 姿态解算完成后的发布时间，默认 µs，大端 |
| 22 | 1 | `check_byte` | `uint8` | 预留，不参与校验，不要求为零 |
| 23 | 1 | `tail_byte` | `uint8` | 固定 `0x5A` |

解析器与主工程采用同样的有效性条件：帧头尾正确、mode 在 0～5、roll/pitch/yaw/bullet_speed
全部有限（拒绝 NaN / Inf）。预留校验位尚未启用；目前没有 CRC 校验。
手眼标定使用姿态和时间戳，弹速与模式不参与插值。

已知线路样本：roll=0.5 rad，pitch=-0.25 rad，yaw=1.25 rad，弹速=15.5 m/s，
时间戳=0x01020304，mode=5：

```text
A5 05 3F 00 00 00 BE 80 00 00 3F A0 00 00 41 78 00 00 01 02 03 04 00 5A
```

## 姿态单位和符号

24 字节协议传入的角度已经是弧度，且 pitch 已与主工程 TF 的 Y 轴旋转方向一致。
标定工具直接执行以下等价计算，不取负、不再进行度转弧度：

```cpp
q = rpyToQuat(feedback.roll_radians, feedback.pitch_radians, feedback.yaw_radians);
// q = AngleAxis(yaw, Z) * AngleAxis(pitch, Y) * AngleAxis(roll, X)
// 等价于主工程 tf2::Quaternion::setRPY(roll, pitch, yaw)。
```

`Serial_driver::rpyToQuat()` 的参数单位随此次迁移改为 rad。
预览中的角度显示和采集姿态文件中的 `rpy_deg` 仍由四元数转换成度；手眼求解算法、
结果矩阵及平移单位不变。

## 流同步

串口的一次 `read()` 不保证对应一帧。`QdStreamParser` 会缓存分片并依次弹出粘连帧：

- 搜索 `buf[i] == 0xA5 && buf[i+23] == 0x5A`；
- 检查载荷有效性；失败后从该候选帧头的下一字节继续搜索，不吞掉后面的有效帧；
- 未找到完整帧时保留最后 23 字节，等待下一次接收；
- 缓存超过 4096 字节时保留末尾 1024 字节，防止噪声使缓存无限增长。

旧 16 字节 int16×100 协议不再支持，不进行自动协议识别。

2026-12-05 起，帧头由 `0xFF` 改为 `0xA5`，帧尾由 `0x0D` 改为 `0x5A`。
24 字节布局与字段编码不变；旧帧头或旧帧尾均被拒绝，电控、主工程与标定工具须同步升级。

## 2026-12-28 步兵 Fight 模式时间戳

根据电控侧提供的说明，云台板本地 BMI088 的三轴姿态来自同一次解算。
`mcu_timestamp` 标记解算完成后的发布时间。原始传感器采样早于此时刻，USB 发送也有自己的时刻。
yaw 无额外 CAN 链路，三轴共用同一份四元数和时间戳。重复快照须保留原发布计数。

- 默认 `Serial.mcu_timestamp_unit: us` 配合主工程 `wire_format: qd24-a5-5a-us`。旧毫秒固件分别选 `ms` 和 `qd24-a5-5a`。
  计数单位由配置指定，帧内没有单位标志。微秒模式下 uint32 每 4294.967296 秒回绕。
  一次读到多帧时，按末帧和各帧计数的无符号差还原接收间隔，允许的最大间隔始终为 200 ms。
- 当前配置开启 `Serial.use_mcu_timestamp`，按主工程 `TimeSynchronizer::map_pose`
  将计数映射到主机单调时钟。旧配置未配置开关时按接收时间处理，切换基准后需重测。
- 正常展开 uint32 回绕。重复计数、孤立倒退和零值回退帧不进入标定缓存。
  连续三次倒退后重新建立基准。遇到明显时钟跳变时清除旧历史，避免跨重启插值。
- 海康取 SDK 主机毫秒戳减去半曝光，再映射到主机单调时钟。
  手眼标定和验证在图像时刻加 `Serial.timeshift_cam_imu`（秒）处做 SLERP。
  最多等 100 ms，缺样时跳过图像。动态标定还要求整个搜索窗口内的姿态间隔不超过 20 ms。
- 动态标定估计当前采集链路的固定偏移，可能包括采样到姿态发布的延迟。
  保持主工程和标定程序的相机配置、时钟映射方式一致，独立验证通过后再对 ROS 偏移取反。
  标定程序不会修改主工程配置。

## 修改记录（2026-11-22）

| 文件 | 修改内容 |
| --- | --- |
| `include/qd_protocol.hpp` | 24 字节帧布局；大端字节数组；弧度反馈和完整元数据 |
| `src/qd_protocol.cpp` | 大端 float32/uint32 解码、mode 和有限值校验、24 字节同步 |
| `src/serial_driver.cpp` / `include/serial_driver.hpp` | 直接以同号弧度构造姿态，移除旧度数换算和 pitch 取负 |
| `config/calibration.yaml` | 串口路径与当前主工程 CH340 固定路径一致；波特率仍为 921600 |
| `tests/unit/test_qd_protocol.cpp` | 固定字节样本、字段单位/符号、全部分片位置、粘包、噪声、非法值与缓存恢复 |
| `tests/unit/test_serial_driver_shutdown.cpp` | 伪终端实际传输 24 字节帧，验证姿态、分片、非法帧恢复、插值及退出 |
| `README.md` / `CLAUDE.md` / `docs/QYG_PROTOCOL.md` / `CMakeLists.txt` | 更新协议说明及相关注释 |

相机内参标定不读串口，因此 `calibrateCamera` 的算法和操作方式不受影响。
`calibrateHandEye`、`validateHandEye` 和工作台中的手眼任务共用 `Serial_driver`，均使用新协议。
工作台和 CLI 的启动命令不变，修改后需要重新编译。

## 回归测试

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

当前实际验证还使用主工程 `wire::encode_feedback()` 产生测试帧，交给标定解析器逐字段
比较，以检查与主工程的字节兼容性。伪终端测试不会打开真实硬件串口。

QYG 39 字节协议的历史组件仍保留在 `include/qyg_protocol.hpp` / `src/qyg_protocol.cpp`，
但没有接入当前 `Serial_driver`，不能通过修改帧长直接切换。
