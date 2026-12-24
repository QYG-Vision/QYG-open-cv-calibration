# OpenCV Calibration — 轮腿相机、手眼与时间偏移标定

基于 OpenCV + yaml-cpp 的标定工具集，覆盖相机内参标定、手眼标定、重投影误差查看和结果验证。支持 HIK 海康工业相机、UVC USB 相机和离线图片目录三种输入源，交互界面为内嵌 Web 服务（浏览器显示），不依赖 OpenCV HighGUI。

## 轮腿实机准备

随附相机参数沿用 main，轮腿实机请重新标定内参、外参及时间偏移。

- DFvision HC7-240-12.5 使用 7×7 对称圆，圆心距 25 mm，圆直径 12.5 mm。同一行首尾圆心跨 6 个间距，应为 150 mm。采集时让 49 个圆完整入镜。测试目录中的棋盘格参数仅匹配随附测试图片。
- 手眼和时间偏移任务使用 **/dev/ttyACM0，921600，32 字节轮腿反馈**。先退出占用相机或串口的 ROS 节点。仅做内参标定时无需电控。
- 若串口已打开却没有姿态，检查电控是否连续输出 [轮腿反馈帧](docs/QD_PROTOCOL.md)，并确认 MCU 毫秒时间随采样递增。

## 核心能力与典型流程

| 可执行程序 | 用途 |
|---|---|
| `calibrateCamera` | 相机内参标定（采集标定板图像 → 计算内参/畸变 → 输出 `camera_calibration.yaml`） |
| `calibrateHandEye` | 手眼标定（采集图像 + 云台姿态 → PnP → 求解 gimbal2camera → 输出 `handeye_calibration.yaml`） |
| `calculateError` | 实时查看重投影误差 RMSE(px)，评估当前内参的实际效果 |
| `validateHandEye` | 固定标定板、转动云台，通过位置一致性验证手眼标定结果 |
| `previewCamera` | 纯预览，不做任何标定处理 |
| `calibrationWorkbench` | 浏览器工作台：统一配置编辑、任务切换、结果确认与重标定备份 |

**推荐完整流程**分两种：

- **工作台流程（推荐）**　启动 `calibrationWorkbench` → 内参标定与确认写回 → 手眼标定与验证 → 动态时间偏移标定 → 时间偏移补偿效果验证
- **经典 CLI 流程**：修改配置 → `calibrateCamera` 得到 `camera_calibration.yaml` → **手动**将内参/畸变回写到 `config/calibration.yaml` → `calibrateHandEye` 采集并计算 → `validateHandEye` 验证

## 标定工作台（推荐入口）

`calibrationWorkbench` 是当前最完整的交互入口，仍然基于同一个 `WebViewer`（默认 `http://localhost:8080`），但不是单纯的视频页，而是内嵌了一个单页应用：

- 左侧可选择内参、手眼、动态时间偏移的标定与验证，也可重新标定内参和手眼外参。
- 中间：实时视频流与操作按钮
- 右侧：`config/calibration.yaml` 的常用字段编辑、结果摘要与最近日志

它相对经典 CLI 的额外能力：

- 内参标定完成后进入“确认阶段”，用户确认后才会把新内参写回 `config/calibration.yaml`
- 重新标定前会自动备份旧结果到 `backups/<task>/<timestamp>/`
- 不必在多个可执行文件之间来回切换，任务状态由统一的 `TaskController` 管理

### 动态时间偏移标定与补偿验证

1. 使用实时相机和连续姿态反馈，先完成内参和手眼验证。工作台会读取当前配置和启动目录中的
   `handeye_calibration.yaml`。固定板和云台底座，保证摆动时整板清晰可见。
2. 选择「动态时间偏移标定」并开始任务。左右各摆约 5°，平滑加减速和换向，连续做 6～10 秒。
   画面上方会提示缺样、板检测和动作进度。最近 12 秒内有效数据达到 30 帧、4 秒、
   主轴总摆幅 6° 和 3 次换向后，点击「计算时间偏移」。重采可点「清空重采」。
3. 点击「开始独立验证」，改变摆动节奏，重新采集并点「对比补偿效果」。本轮只检验固定候选值。
   相对原配置角度均方根误差降低超过 5% 且不高于零偏移时，可点击「仅写标定配置」。
   未确认时保留原配置。单独启动「时间偏移补偿效果验证」可比较已配置偏移与零偏移。
4. 工作台在启动目录分别保存本轮的 `timeshift_calibration.yaml` 和 `timeshift_validation.yaml`。
   候选值在本次工作台会话中传递。页面显示毫秒，写入的 `Serial.timeshift_cam_imu` 使用秒，
   姿态查询时刻等于图像时刻加偏移。更换相机、采集方式或时间戳基准后需重测。

### 轮腿时间诊断与配置写入

从本仓库根目录运行 `./build/calibrationWorkbench`，默认使用
`../src/rm_bringup/config/node_params/serial_driver_params.yaml`。
分开部署时用 `--leg-yaml=/ros_ws/src/rm_bringup/config/node_params/serial_driver_params.yaml`
指定实际轮腿源文件。工作台进程需要能访问该目录。源配置与运行节点不在同一环境时，先确认实际加载路径。

- **先排时间**。使用实车相同的海康、曝光、分辨率、内外参及 MCU 采样协议。固定底座和标定板，先慢速左右摆，再用另一段接近实际跟随的加减速和反向动作独立验证。两次都要保持整板可见。
- **看误差曲线**。两份 YAML 均给出 −60 至 +60 ms 的 121 点 RMSE 曲线（按图像查询偏移排序）、左右摆动的最低点、最低值 1% 以内的范围、候选相邻 ±1 ms 误差、峰值速度、固定板世界 yaw 峰值偏差。独立验证仍按锁定的候选评分，另一个最低点只用于诊断。1% 范围是灵敏度指标，不是置信区间。0 ms 只表示本次整数毫秒搜索没有更好的偏移。
- **看逐帧记录**。同目录的 `timeshift_{calibration,validation}_imu.csv` 包含已接受的 MCU 计数、PC 接收与映射时刻、相对接收年龄和 yaw。`*_frames.csv` 包含图像时刻、云台系板中心方向、零偏移与候选下插值的 IMU yaw 和世界 yaw。时间为同机 steady 纳秒，角度为 rad。接收年龄不能直接当成补偿。每轮会覆盖同阶段报告，复测前保留旧文件。
- **复测提示**。以 ±10 ms 姿态差估计 yaw 速度，超过 5°/s 的左右方向各需至少 8 帧。左右最低点差超过 4 ms、1% 范围宽于 4 ms、独立最低点偏离候选超过 2 ms、映射间隔偏离 MCU 间隔超过 2 ms 或最低点在边界时，先排查并重采。这些是工程筛查阈值，尚需用实车调整。
- **写时间**。启用 MCU 采样且两段无上述提示时，单独以轮腿文件现值为基准，独立验证 RMSE 改善超过 5% 且不差于零偏移才开放「仅写轮腿时间偏移」。轮腿向姿态时间加偏移，故 `timestamp_offset = -timeshift_cam_imu`（秒）。工作台已经换算，直接覆盖。原值相同无需写入。原有「仅写标定配置」仍单独按本地配置改善条件验收，互不覆盖。
- **写内外参**。确认本地内参后或手眼计算成功后，结果区可分别写入主相机。时间独立验证通过或偏移已相同且复测无异常时，可在结果区合并写入。核对 `camera_calibration.yaml`、已确认的内参、`handeye_calibration.yaml` 来自同一台 6 mm 相机。内参写入同分辨率 `camera_info.yaml` 的 K、D、R、P，外参写入 `launch_params.yaml` 的 `gimbal2camera.xyz/rpy`（m、rad，保留 xacro 引号）。不修改副相机、曝光或串口协议。
- 各按钮仅在点击后写入，写前比较快照，在目标旁保存带时间戳的 .bak，先暂存再逐文件替换，异常尝试回滚。多文件替换不保证断电原子性。重启加载这些配置的节点后生效。若目录只读或结果缺失，请查看结果区和日志。

海康图像与主工程使用同一取时方式，以 SDK 帧信息 `nHostTimeStamp`（系统时间，ms）减去
`HIK.exposure_time`（µs）的一半估算曝光中点。标定工具再把这个时刻映射到姿态使用的
`steady_clock`。取帧返回后的时钟读数只用于转换时钟，无效主机戳会告警并跳过该帧。
旧版用取帧返回时刻打戳，升级后请在与主工程相同的采集条件下重新标定并独立验证时间偏移。

MCU 时间通过串口接收时刻映射到主机时钟。结果包含这条采集链路的固定偏差。ROS 的 `timestamp_offset` 加在姿态时间戳上，与这里的查询偏移方向相反，不能直接复制数值。确认写回只修改本仓库配置。

计算在 ±60 ms 内每隔 1 ms 搜索一次。所有候选共用同一批能完整插值的图像，
比较标定板中心在世界系中的方向与其平均方向的夹角。清晰度沿用内参采集阈值，
单帧重投影误差超过 2 px 或姿态间隙超过 20 ms 的数据不参与计算。
这些阈值用于初步筛选，无法保证实车绝对精度。功能仅使用图像和带时间戳的姿态，不依赖兵种字段。

## 代码结构总览

```
.
├── apps/                   # 6 个薄入口（main），只处理 CLI / 路由 / 主循环
│   ├── calibrateCamera.cpp
│   ├── calibrateHandEye.cpp
│   ├── calculateError.cpp
│   ├── validateHandEye.cpp
│   ├── previewCamera.cpp
│   └── calibrationWorkbench.cpp
├── src/                    # 所有共享逻辑（编译为 calibration_core 静态库）
│   ├── calibrate.cpp           # Calibrate 门面
│   ├── intrinsic_calibrator.cpp # 内参标定
│   ├── extrinsic_calibrator.cpp # 外参（手眼）标定
│   ├── calibration_validation.cpp # 验证与重投影误差
│   ├── auto_collector.cpp      # ROS 风格自动采集器
│   ├── task_controller.cpp     # 工作台任务状态机
│   ├── config_manager.cpp      # YAML <-> JSON 桥接
│   ├── backup_manager.cpp      # 重标定前结果备份
│   ├── device_factory.cpp      # 根据 YAML 的 device: 字段创建输入源
│   ├── hik_camera.cpp          # HIK 海康相机（后台线程 + 线程安全队列）
│   ├── uvc_camera.cpp          # UVC USB 相机（cv::VideoCapture）
│   ├── image_reader.cpp        # 离线图片读取
│   ├── serial_driver.cpp       # 串口 IMU 姿态数据读取
│   ├── uart_transporter.cpp    # UART 底层传输
│   └── web_viewer.cpp          # 嵌入式 HTTP/MJPEG 服务器
├── include/                # 公共头文件（与 src/ 一一对应，含 workbench_page.hpp）
├── config/
│   └── calibration.yaml    # 所有可执行程序共享的运行时配置
├── backups/                # 工作台重新标定时自动生成的历史备份
├── hikSDK/                 # 海康 SDK 头文件与库文件（非业务核心）
├── tests/
│   ├── unit/               # 库级单元测试（ThreadSafeQueue、AutoCollector、ImageReader、IntrinsicCalibrator）
│   └── integration/        # CLI 黑盒集成测试（手眼离线标定流程）
└── CMakeLists.txt          # C++17，CMake 3.14+，所有 target 在此定义
```

**阅读顺序建议**：先看 `apps/calibrateCamera.cpp` 理解完整主循环，再看 `include/calibrate.hpp` 了解门面 API，然后按兴趣深入 `intrinsic_calibrator.*`、`extrinsic_calibrator.*`、`device_factory.cpp`。

## 运行时数据流

经典 CLI 可执行程序的运行链路高度一致：

1. **解析参数** → `cv::CommandLineParser` 解析 `--config-path` 等参数
2. **创建设备** → `qd::app::create_device(config_path)` 读取 YAML 中 `device:` 字段，构造对应的设备实例（返回 `DeviceContext`，含 `wait_time` 提示）
3. **构造标定门面** → `qd::calibrate::Calibrate(config_path)` 内部创建 `IntrinsicCalibrator` / `ExtrinsicCalibrator` / `CalibrationValidation` 三个委托对象
4. **初始化 WebViewer** → `qd::WebViewer(8080)` 启动嵌入式 HTTP 服务
5. **主循环** → `device->read(img, timestamp)` 获取帧 → `viewer.imshow()` 推送到浏览器 → `viewer.waitKey()` 接收按键 → 按键分发到标定门面的对应方法
6. **标定计算** → 门面方法委托给三个内部类执行，结果写入 YAML

```
  config/calibration.yaml
         │
         ▼
  qd::app::create_device()  ──► Device (Hik_Camera / UVC_Camera / Image_Reader)
         │
         ▼
  主循环 (apps/*.cpp)
         │
         ├──► viewer.imshow() / viewer.waitKey()   (展示 + 输入)
         │
         └──► qd::calibrate::Calibrate  (门面)
                │
                ├──► IntrinsicCalibrator     (内参标定 + 自动采集)
                ├──► ExtrinsicCalibrator      (手眼标定 + PnP)
                └──► CalibrationValidation    (重投影误差 + 位置一致性验证)
```

`calibrationWorkbench` 在这条链路之上再包了一层：

```text
浏览器 SPA (WORKBENCH_PAGE)
        │
        ▼
  /api/config /api/tasks /api/session
        │
        ▼
   TaskController
        │
        ├──► ConfigManager   (配置读写)
        ├──► BackupManager   (重标定备份)
        ├──► Serial_driver   (按需启停)
        └──► Calibrate       (真正的标定逻辑)
```

## 关键模块说明

### 设备层（Device）

`qd::Device::Device`（`include/device.hpp`）是纯虚接口，定义了 `read(img, timestamp)` 和 `is_exhausted()`。三个实现：

- **Hik_Camera** — 后台线程持续抓图 + `ThreadSafeQueue` 缓冲，`read()` 取最新帧，永不耗尽
- **UVC_Camera** — 封装 `cv::VideoCapture`，`read()` 直接读取，永不耗尽
- **Image_Reader** — 按序读取目录下图片，`is_exhausted()` 返回 `true` —— **唯一会耗尽的设备**

工厂 `qd::app::create_device()`（`src/device_factory.cpp`）是添加新输入源时的唯一修改点。

### 标定层（Calibrate）

`qd::calibrate::Calibrate`（`include/calibrate.hpp`）是薄门面，三种能力由三个内部类分别承担：

- **IntrinsicCalibrator** — 棋盘/圆点检测、ROS 风格自动采集（`auto_collector`）、`cv::calibrateCamera` 调用、结果 YAML 保存
- **ExtrinsicCalibrator** — 手眼数据采集、PnP 求解 `board2camera`、离线文件夹加载、`cv::calibrateRobotWorldHandEye` 调用、`handeye_calibration.yaml` 保存
- **CalibrationValidation** — 重投影误差叠加显示（`display_error`）、手眼 YAML 加载（兼容新旧格式）、在线位置一致性验证（`validate_handeye`）

### 自动采集（AutoCollector）

`include/auto_collector.hpp` / `src/auto_collector.cpp` — 直接移植自 ROS `image_pipeline/camera_calibration` 的 `calibrator.py`（BSD-3）。在 4 维归一化参数空间（X / Y / Size / Skew）中对样本去重，跟踪各维度覆盖进度，在画面上绘制 ROS 风格的进度条。运行时按 `a` 键切换。

### 姿态输入（Serial_driver）

`Serial_driver`（`include/serial_driver.hpp`）通过 `UartTransporter` 从串口读取 **轮腿 32 字节大端 float32 反馈帧**（roll、pitch、yaw 单位为 rad，pitch 向下为正），在后台线程构造与主工程 TF 同号的四元数，通过球面插值（SLERP）提供与相机帧时间戳对齐的姿态。协议布局、姿态有效性和时间约定见 [QD_PROTOCOL.md](docs/QD_PROTOCOL.md)。CLI 和工作台的手眼标定、验证共用该逻辑。示例配置启用 `Serial.use_mcu_timestamp`，旧配置缺省使用接收时间。`Serial.timeshift_cam_imu` 单位为秒，按相机时间加偏移查询姿态，默认 0。无有效插值时跳过该帧。

### 展示层（WebViewer）

`qd::WebViewer`（`include/web_viewer.hpp`）提供 `cv::imshow` / `cv::waitKey` / `cv::namedWindow` 风格的 API，但底层是嵌入式 HTTP/MJPEG 服务器（默认端口 8080）。用户在浏览器打开 `http://localhost:8080`，点击页面获得焦点后通过键盘操作。

### 工作台层（Workbench）

`apps/calibrationWorkbench.cpp` 在 `WebViewer` 中注入 `WORKBENCH_PAGE`（`include/workbench_page.hpp`），并注册一组简单的 HTTP API：

- `GET /api/config` / `POST /api/config`：通过 `ConfigManager` 读取和写回 `config/calibration.yaml`
- `GET /api/tasks` / `POST /api/tasks/start` / `POST /api/tasks/stop` / `POST /api/tasks/action`：通过 `TaskController` 驱动任务状态机
- `GET /api/session`：聚合任务状态、最近日志和设备类型供前端轮询

如果你要扩展工作台，通常要同时修改三层：

- `TaskController`：新增任务类型、动作、状态迁移
- `ConfigManager`：新增可编辑配置字段的 JSON/YAML 映射
- `WORKBENCH_PAGE`：新增任务卡片、表单项或前端动作

## 配置耦合与阅读重点

以下几点既影响行为理解，也影响代码分支，不只是操作细节：

- **内参回写分为两套流程**：经典 CLI 中，`calibrateCamera` 产出的 `camera_calibration.yaml` 不会自动写入 `config/calibration.yaml`，必须手动回写后再做手眼标定或误差验证。`calibrationWorkbench` 中则会先进入确认阶段，只有用户接受后才会写回配置。
- **IMG 模式的行为不同**：`Image_Reader` 是唯一 `is_exhausted()` 返回 `true` 的设备。在 IMG 模式下，`calibrateCamera` 会先预览每张图片的角点识别结果，由用户决定是否收集；全部图片读完后自动触发标定并退出。
- **键盘依赖浏览器焦点**：WebViewer 的按键捕获依赖浏览器页面获得焦点。如果按键无响应，检查是否点击了页面。
- **`calibrateCamera` 中自动采集的行为差异**：自动采集开启时实时识别标定板并按覆盖度去重；关闭时按 `s` 仅保存原始图像，标定板识别推迟到按 `c` 开始标定时才执行。
- **设备选择的三态分支**：`device: HIK / UVC / IMG` 决定了设备构造、`wait_time` 值（IMG 为 0，其他为 1）、以及是否走 IMG 专用循环。
- **工作台的任务与配置是多点同步的**：新增任务不仅要改 C++ 枚举和状态机，还要改 `calibrationWorkbench.cpp` 的字符串解析和 `workbench_page.hpp` 里的前端定义；新增可编辑配置字段也要同时更新前端和 `ConfigManager`。

## 环境依赖与构建

```bash
# 依赖
sudo apt install -y cmake g++ libopencv-dev libyaml-cpp-dev libfmt-dev libeigen3-dev

# 海康相机 udev 规则（非 root 访问）
sudo tee /etc/udev/rules.d/80-drivers-SDK-2bdf.rules >/dev/null <<'EOF'
ACTION=="add", SUBSYSTEM=="usb", ATTRS{idVendor}=="2bdf", MODE="0666", GROUP="plugdev"
EOF
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=usb --attr-match=idVendor=2bdf

# 构建
cmake -S . -B build
cmake --build build -j

# 可选：构建并运行测试
cmake -S . -B build -DBUILD_TESTING=ON && cmake --build build -j
ctest --test-dir build --output-on-failure
```

## 配置说明

主配置文件 `config/calibration.yaml`，所有可执行程序共用。关键字段：

```yaml
device: HIK               # HIK / UVC / IMG
pattern: circles          # chessboard / circles / acircles
pattern_rows: 7
pattern_cols: 7
square_size: 25           # 相邻圆心距，mm

camera_matrix: [...]      # 相机内参（手眼标定和重投影误差的输入）
distort_coeffs: [...]     # 畸变系数

Serial:                   # 手眼与时间偏移标定、验证共用
  port_name: /dev/ttyACM0
  baud_rate: 921600
  use_mcu_timestamp: true  # 姿态采样时刻，ms
  timeshift_cam_imu: 0.0   # 秒，查询时刻 = 图像时刻 + 偏移

camera_calib_save_path: ./camera_calib_images
handeye_calib_save_path: ./handeye_calib_data
```

`HIK:` / `UVC:` / `IMG:` 子段分别为对应设备的参数，仅在该设备被选中时读取。

## 各程序启动方式

```bash
# 相机标定
./build/calibrateCamera [--config-path=config/calibration.yaml]

# 手眼标定（在线采集）
./build/calibrateHandEye [--config-path=config/calibration.yaml]

# 手眼标定（离线重算）
./build/calibrateHandEye -l -d ./handeye_calib_data

# 实时重投影误差查看
./build/calculateError [--config-path=config/calibration.yaml]

# 手眼标定验证
./build/validateHandEye [--config-path=config/calibration.yaml] [--handeye-path=handeye_calibration.yaml]

# 相机预览
./build/previewCamera [--config-path=config/calibration.yaml]

# 浏览器工作台（推荐）
./build/calibrationWorkbench [--config-path=config/calibration.yaml]
```

### 通用操作键

| 键 | 作用 |
|---|---|
| `s` | 手动采集当前帧 |
| `a` | 切换自动采集（IMG 模式不可用） |
| `Space` | 跳过当前离线图片（主要用于 `calibrateCamera` 的 IMG 模式和工作台离线流） |
| `c` | 开始标定计算 |
| `r` | 重置验证统计（仅 `validateHandEye`） |
| `ESC` | 退出 |

`calibrationWorkbench` 同时提供页面按钮，很多操作不必依赖键盘；但浏览器页面仍需要焦点，快捷键才会生效。

### 手眼结果的单位与 QD 坐标约定

手眼采集是**手动采集**：固定标定板和云台底座，改变云台 yaw/pitch，停稳后点击“采集”，
观察样本数递增。预览只显示当前帧的角点，不再叠画历史角点。采集结束点击“开始计算”；
`handeye_calib_data` 中的图像/姿态是原始样本，求解结果为启动目录下的 `handeye_calibration.yaml`。

结果文件 `format_version: 2` 同时包含：

- `R_camera2gimbal`：行优先的 9 个完整 double 精度数值，相机光学系（右、下、前）到云台系（前、左、上）。
- `t_camera2gimbal`：3 个平移数值，`t_camera2gimbal_unit: m`。
- `gimbal2camera.xyz/rpy`：可手动复制到 QD `launch_params.yaml` 的配置。
  对应 TF parent=`gimbal_link`、child=`camera_link`；xyz 为 m，rpy 为 **roll pitch yaw，rad**。
  已计入 camera_link 与 optical 系之间的固定旋转，不应再额外翻转 pitch。
  字符串内嵌引号是为 QD 的 xacro 命令参数保留的；直接编辑 URDF 的 `origin` 时只使用引号内的数字。

矩阵满足 `p_gimbal = R_camera2gimbal * p_camera_optical + t_camera2gimbal`，两侧坐标均为 m。
数值以 17 位有效数字保存；这避免存储截断，但不代表测量具有 17 位精度。
标定板尺寸配置与内部 PnP 仍为 mm，内参重投影和手眼验证的距离/平移/标准差显示统一为 m。

“手眼验证”会先加载结果并检查版本、坐标系、单位、有限值和旋转合法性；同时提供矩阵与 RPY 时会核对一致性。
画面采用英文提示，避免 OpenCV 字体显示问号。验证时保持标定板和底座不动，转动云台观察世界位置的一致性；
原有 0.01/0.02 阈值按 m 比较，它们只是显示提示，不是精度验收保证。
旧版显式 `R_camera2gimbal/t_camera2gimbal` 矩阵仍支持（平移按 m）；
仅有 `gimbal2camera`、没有版本号的旧文件因 RPY 顺序存在歧义，需要由原始数据离线重算。
本仓库不会自动修改 QD 机器人配置。

## 常见问题

- **浏览器无画面**：确认程序已启动，查看终端日志中 WebViewer 输出的地址列表，本机访问 `http://localhost:8080`
- **按键无效**：点击页面使其获得焦点后再按键
- **一直提示图像为空**：检查 `device` 配置及对应设备路径/图片路径
- **手眼标定效果差**：确保采集姿态覆盖充分，且采集时标定板在世界坐标系中位置固定
- **IMG 模式行为不符合预期**：IMG 模式下 `calibrateCamera` 走独立循环，先预览角点再决定是否收集，全部读完自动触发标定
- **手眼标定/误差计算无结果**：经典 CLI 流程下，确认已将 `calibrateCamera` 产出的内参/畸变系数回写到 `config/calibration.yaml`；工作台流程下，确认你已经在“内参确认”阶段点击了接受写回
- **重新标定后想回滚**：查看 `backups/intrinsic/` 或 `backups/handeye/` 下按时间戳保存的旧结果
- **`previewCamera` 启动失败**：它只支持实时设备，不支持 `device: IMG`
