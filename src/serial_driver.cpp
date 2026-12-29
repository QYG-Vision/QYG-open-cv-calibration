#include "qd_protocol.hpp"
#include "serial_driver.hpp"
#include "uart_transporter.hpp"
#include <cmath>
#include <cstddef>
#include <fmt/core.h>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace qd {

bool McuRateMonitor::observe(PoseTimeline::Time rx, const std::vector<PoseTimeline::McuPose>& batch,
                             std::optional<McuTimestampUnit> configured) {
    using namespace std::chrono_literals;
    if (batch.empty()) return false;
    bool restart = !last_tick_;
    for (const auto& pose : batch) {
        if (last_tick_) {
            const uint32_t delta = pose.tick - *last_tick_;
            if (delta == 0) {
                ++stats_.duplicates;
                backwards_ = 0;
                continue;
            }
            if (delta >= 0x80000000U) {
                ++stats_.out_of_order;
                // 同一个旧包反复到达不能触发重启，等待新计数连续前进。
                const uint32_t step = pose.tick - backward_tick_;
                if (!backwards_ || step >= 0x80000000U)
                    backwards_ = 1;
                else if (step != 0)
                    ++backwards_;
                backward_tick_ = pose.tick;
                if (backwards_ < 3) continue;
                restart = true;
            }
            if (rx - last_advance_ > TIMEOUT || delta > 2'000'000U) restart = true;
        }
        backwards_ = 0;
        last_advance_ = rx;
        last_tick_ = pose.tick;
        ++changes_;
    }

    // 首批可能已在串口积压，取批尾为基准。重启、断流后重新计时，保留累计诊断。
    if (restart) {
        stats_.ticks_per_second = stats_.pose_hz = 0;
        stats_.detected.reset();
        mismatch_pending_ = false;
    } else if (last_advance_ - start_ < 250ms || changes_ < 8) {
        return false;
    } else {
        const double seconds = std::chrono::duration<double>(last_advance_ - start_).count();
        stats_.ticks_per_second = (*last_tick_ - start_tick_) / seconds;
        stats_.pose_hz = changes_ / seconds;
        const auto rate = stats_.ticks_per_second;
        if (rate >= 500'000 && rate <= 2'000'000)
            stats_.detected = McuTimestampUnit::Microseconds;
        else if (rate >= 500 && rate <= 2'000)
            stats_.detected = McuTimestampUnit::Milliseconds;
        else
            stats_.detected.reset();
    }
    start_ = last_advance_;
    start_tick_ = *last_tick_;
    changes_ = 0;
    // 连续两窗不符才报警，防止单次调度延迟误判。已经混入错误单位的任务必须重采。
    const bool mismatch = configured && stats_.detected && configured != stats_.detected;
    const bool alarm = mismatch && mismatch_pending_ && !stats_.mismatch;
    stats_.mismatch |= alarm;
    mismatch_pending_ = mismatch;
    return alarm;
}

McuRateMonitor::Reading McuRateMonitor::reading(PoseTimeline::Time now) const {
    auto result = stats_;
    if (last_tick_ && now - last_advance_ > TIMEOUT) {
        result.stale = true;
        result.ticks_per_second = result.pose_hz = 0;
        result.detected.reset();
    }
    return result;
}

} // namespace qd

Serial_driver::Serial_driver(const std::string& config_path) {
    auto yaml = YAML::LoadFile(config_path);

    auto port_name = yaml["Serial"]["port_name"].as<std::string>();
    auto baud_rate = yaml["Serial"]["baud_rate"].as<int>();

    use_mcu_ = yaml["Serial"]["use_mcu_timestamp"].as<bool>(false);
    const auto unit = yaml["Serial"]["mcu_timestamp_unit"];
    const auto unit_name = unit ? unit.as<std::string>() : "ms";
    timeline_ = qd::PoseTimeline(qd::parse_mcu_timestamp_unit(unit_name));
    if (use_mcu_ && !unit) {
        fmt::print("旧配置缺少 Serial.mcu_timestamp_unit，按毫秒读取。微秒固件请设置 us。\n");
    }
    fmt::print("姿态时间来源：{}\n", use_mcu_ ? "MCU (" + unit_name + ")" : "主机接收时间");
    const double shift = yaml["Serial"]["timeshift_cam_imu"].as<double>(0.0);
    if (!std::isfinite(shift) || std::abs(shift) > 5)
        throw std::invalid_argument("Serial.timeshift_cam_imu must be within +/-5 seconds");
    shift_ = std::chrono::round<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(shift));

    // debug
    fmt::print("import port_name: {} \n", port_name);
    fmt::print("import baud_rate: {} \n", baud_rate);

    uart_transporter = std::make_unique<UartTransporter>(port_name, baud_rate);

    bool opened = false;
    for (int attempt = 0; attempt < 5; ++attempt) {
        if (uart_transporter->open()) {
            opened = true;
            break;
        }
        fmt::print("serial open failed, retrying... ({}/5)\n", attempt + 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    if (!opened) {
        throw std::runtime_error("serial open failed: " + port_name);
    }

    // 两车协议均直接传输弧度，与主工程 setRPY(roll, pitch, yaw) 同号。
    // pitch 向下为正，不能再沿用旧协议的取负和度转弧度逻辑。
    daemon_thread_ = std::thread([this]() {
        std::vector<qd::PoseTimeline::McuPose> batch;
        batch.reserve(sizeof(tmp_buffer_) / sizeof(qd::qdproto::QdReceiveFrame) + 1);
        const auto configured = use_mcu_ ? std::optional(timestamp_unit()) : std::nullopt;
        while (running_) {
            const auto capacity =
                use_mcu_ ? sizeof(tmp_buffer_) : sizeof(qd::qdproto::QdReceiveFrame);
            const int n = uart_transporter->read(tmp_buffer_, capacity);
            if (n <= 0)
                continue;
            const auto before = std::chrono::steady_clock::now();
            const auto wall = std::chrono::system_clock::now();
            const auto rx = before + (std::chrono::steady_clock::now() - before) / 2;
            batch.clear();
            qd_parser_.append(tmp_buffer_, static_cast<size_t>(n));
            {
                std::lock_guard<std::mutex> lock(mutex_);
                while (auto frame = qd_parser_.pop_frame()) {
                    const auto fb = qd::qdproto::decode_gimbal_feedback(*frame);
                    feedback_ = fb;
                    // MCU 时间已对应快照源时刻，年龄只用于诊断和有效性判断。
                    if (!fb.pose_valid())
                        continue;
                    const auto q = rpyToQuat(fb.roll_radians, fb.pitch_radians, fb.yaw_radians);
                    batch.push_back({ fb.mcu_timestamp, q });
                    if (!use_mcu_)
                        timeline_.push(rx, std::nullopt, q);
                }
                if (rate_monitor_.observe(rx, batch, configured)) {
                    fmt::print(stderr, "MCU 计数速率与时间戳单位不符，请核对电控和配置后重启任务。\n");
                }
                if (use_mcu_ && !batch.empty())
                    timeline_.push_batch(rx, wall, batch);
            }
            ready_.notify_all();
        }
    });
    fmt::print("open serial finish \n");
}

qd::PoseTimeline Serial_driver::pose_history() {
    std::lock_guard<std::mutex> lock(mutex_);
    return timeline_;
}

Serial_driver::~Serial_driver() {
    running_ = false;
    if (daemon_thread_.joinable())
        daemon_thread_.join();
    if (uart_transporter)
        uart_transporter->close();
}

Eigen::Quaterniond Serial_driver::read(std::chrono::steady_clock::time_point timestamp) {
    if (auto q = read_aligned(timestamp)) return *q;
    std::lock_guard<std::mutex> lock(mutex_);
    return timeline_.latest();
}

std::optional<Eigen::Quaterniond> Serial_driver::read_aligned(qd::PoseTimeline::Time timestamp) {
    const auto target = timestamp + shift_;
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait_for(lock, std::chrono::milliseconds(100), [&] {
        return rate_monitor_.mismatch() || !timeline_.pending(target);
    });
    if (rate_monitor_.mismatch()) return {};
    return timeline_.sample(target);
}

/**
 * @brief 欧拉角转四元数，输入弧度制
 * 
 * @param roll 横滚角，rad
 * @param pitch 俯仰角，rad，向下为正
 * @param yaw 偏航角，rad，向左为正
 * @return Eigen::Quaterniond 归一化的四元数
 */
Eigen::Quaterniond Serial_driver::rpyToQuat(double roll, double pitch, double yaw) {
    Eigen::AngleAxisd rollAngle(roll, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitchAngle(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yawAngle(yaw, Eigen::Vector3d::UnitZ());

    // 注意顺序：Z * Y * X，对应 yaw-pitch-roll
    Eigen::Quaterniond q = yawAngle * pitchAngle * rollAngle;
    return q.normalized();
}
