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

Serial_driver::Serial_driver(const std::string& config_path) {
    auto yaml = YAML::LoadFile(config_path);

    auto port_name = yaml["Serial"]["port_name"].as<std::string>();
    auto baud_rate = yaml["Serial"]["baud_rate"].as<int>();

    use_mcu_ = yaml["Serial"]["use_mcu_timestamp"].as<bool>(false);
    const auto unit = yaml["Serial"]["mcu_timestamp_unit"].as<std::string>("us");
    if (unit != "us" && unit != "ms")
        throw std::invalid_argument("Serial.mcu_timestamp_unit must be us or ms");
    const bool microseconds = unit == "us";
    using Unit = qd::PoseTimeline::Unit;
    timeline_ = qd::PoseTimeline(microseconds ? Unit::Microseconds : Unit::Milliseconds);
    fmt::print("MCU timestamp unit: {}, sync enabled: {}\n", unit, use_mcu_);
    const double shift = yaml["Serial"]["timeshift_cam_imu"].as<double>(0.0);
    if (!std::isfinite(shift) || std::abs(shift) > 5)
        throw std::invalid_argument("Serial.timeshift_cam_imu must be within +/-5 seconds");
    shift_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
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

    // 24 字节协议直接传输弧度；与主工程 setRPY(roll, pitch, yaw) 同号。
    // pitch 向下为正，不能再沿用旧协议的取负和度转弧度逻辑。
    daemon_thread_ = std::thread([this, microseconds]() {
        std::vector<qd::qdproto::GimbalFeedbackRadians> batch;
        while (running_) {
            const int n = uart_transporter->read(tmp_buffer_, sizeof(tmp_buffer_));
            if (n <= 0) continue;
            const auto rx = std::chrono::steady_clock::now();
            qd_parser_.append(tmp_buffer_, static_cast<size_t>(n));
            batch.clear();
            while (auto frame = qd_parser_.pop_frame())
                batch.push_back(qd::qdproto::decode_gimbal_feedback(*frame));
            if (batch.empty()) continue;

            // 一次读取可能含多份完整姿态。仅对连续的小间隔按末帧发布时间还原间隔，
            // 防止 PLL 把同批姿态都夹到同一个接收时刻。零计数不能作为锚点。
            const auto last = batch.back().mcu_timestamp;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                for (const auto& fb : batch) {
                    const auto q = rpyToQuat(fb.roll_radians, fb.pitch_radians, fb.yaw_radians);
                    const uint32_t age = last - fb.mcu_timestamp;
                    // 先按 uint32 展开同批回绕，再转为物理时长，保留亚毫秒间隔。
                    const auto elapsed = microseconds ? std::chrono::microseconds(age)
                                                      : std::chrono::milliseconds(age);
                    const bool same_batch = use_mcu_ && last && fb.mcu_timestamp
                        && elapsed <= std::chrono::milliseconds(200);
                    const auto time = same_batch ? rx - elapsed : rx;
                    timeline_.push(time, use_mcu_ ? std::optional<uint32_t>(fb.mcu_timestamp)
                                                 : std::nullopt, q);
                }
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
    ready_.wait_for(lock, std::chrono::milliseconds(100), [&] { return !timeline_.pending(target); });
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
