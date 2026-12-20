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
| 串口设备 | `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`，与当前主工程配置一致 |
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
| 0 | 1 | `header` | `uint8` | 固定 `0xFF` |
| 1 | 1 | `mode` | `uint8` | 模式 0～5 |
| 2 | 4 | `roll` | `float32` | rad，大端 |
| 6 | 4 | `pitch` | `float32` | rad，向下为正，大端 |
| 10 | 4 | `yaw` | `float32` | rad，向左为正，大端 |
| 14 | 4 | `bullet_speed` | `float32` | m/s，大端 |
| 18 | 4 | `mcu_timestamp` | `uint32` | 电控采样时间，ms，大端 |
| 22 | 1 | `check_byte` | `uint8` | 预留，不参与校验，不要求为零 |
| 23 | 1 | `tail_byte` | `uint8` | 固定 `0x0D` |

解析器与主工程采用同样的有效性条件：帧头尾正确、mode 在 0～5、roll/pitch/yaw/bullet_speed
全部有限（拒绝 NaN / Inf）。预留校验位尚未启用；目前没有 CRC 校验。
手眼标定使用姿态和采样时间。弹速、模式不参与姿态计算。

已知线路样本：roll=0.5 rad，pitch=-0.25 rad，yaw=1.25 rad，弹速=15.5 m/s，
时间戳=0x01020304，mode=5：

```text
FF 05 3F 00 00 00 BE 80 00 00 3F A0 00 00 41 78 00 00 01 02 03 04 00 0D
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

- 搜索 `buf[i] == 0xFF && buf[i+23] == 0x0D`；
- 检查载荷有效性；失败后从该候选帧头的下一字节继续搜索，不吞掉后面的有效帧；
- 未找到完整帧时保留最后 23 字节，等待下一次接收；
- 缓存超过 4096 字节时保留末尾 1024 字节，防止噪声使缓存无限增长。

旧 16 字节 int16×100 协议不再支持，不进行自动协议识别。

## 采样时间与对齐（2026-12-20）

**电控侧**保持原 24 字节布局。偏移 18～21 必须填写这组姿态对应的 IMU 采样时刻，
使用单调递增的毫秒计数，按大端写出。不要填串口发送时间、帧号或固定零。
计数可从零启动，约 49.71 天自然回绕。例如 1000 ms 编码为 `00 00 03 E8`，
下一次 1005 ms 为 `00 00 03 ED`。建议 200 Hz，每 5 ms 一帧，同一毫秒只保留一次采样。
若电控已按上述要求发包，无需修改固件。

**视觉侧**在 `config/calibration.yaml` 的现有 `Serial` 下配置，或在工作台编辑后重启手眼任务。

```yaml
Serial:
  port_name: /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0
  baud_rate: 921600
  use_mcu_timestamp: true
  timeshift_cam_imu: 0.0
```

- 仓库示例启用 MCU 时间。旧配置缺少开关时默认关闭，按主机接收时刻处理。
  固件暂时没有有效计时器时可显式设为 `false`，粘包内的采样间隔此时无法恢复。
- 按 [Kalibr YAML 格式](https://github.com/ethz-asl/kalibr/wiki/yaml-formats)
  使用 `t_imu = t_cam + timeshift_cam_imu`，单位为秒。比如相机时间为 10.000 s，
  偏移 −0.004 时查询 9.996 s 的姿态。默认 0 表示未补偿。一次查询最多等 100 ms，
  较大正偏移可能无法及时取得右侧样本。
- 视觉端展开 uint32 差值，以主机 steady_clock 接收时刻减去 MCU 已过时间估算起点，
  追踪较低延迟，允许起点每秒向后调 1 ms。同批到达的姿态仍按 MCU 间隔排列。
  重复和不超过 100 ms 的小幅倒退被忽略，更大倒退、超过 1 秒的采样或接收间隔触发重建。
  短时间内重启与乱序可能无法区分，重启电控后建议重新启动采集。
- 最多缓存 5000 个姿态。精确命中时直接取值，否则在间隔不超过 100 ms 的相邻姿态间
  做 SLERP。无有效样本时 CLI 和工作台显示 `IMU sync unavailable` 并跳过该帧。
  持续出现时检查串口、计数增量、单位、频率及偏移方向。

### 与 Kalibr 联调的边界

单向串口无法分离固定传输延迟与时钟偏差。HIK 使用取帧时刻减半曝光时间，
UVC 使用取帧完成时刻。只有相机打戳方式、IMU 时间映射和采集链路与标定时一致，
才可直接填入对应相机的 Kalibr 偏移。更换链路后需要重新测量。手眼采集仍建议停稳后保存。

工作台的「动态时间偏移标定」可以通过固定板与连续姿态估计当前采集链路的有效偏移，
并用另一段动作验证。普通手眼任务只应用已配置的偏移。若要运行
[Kalibr 相机–IMU 联合标定](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration)，
还须另外采集带时间戳的三轴角速度、三轴加速度和标定板图像。此帧的欧拉角不能替代原始 IMU 测量。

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
