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

    // 两车协议均直接传输弧度，与主工程 setRPY(roll, pitch, yaw) 同号。
    // pitch 向下为正，不能再沿用旧协议的取负和度转弧度逻辑。
    daemon_thread_ = std::thread([this]() {
        std::vector<qd::PoseTimeline::McuPose> batch;
        batch.reserve(sizeof(tmp_buffer_) / sizeof(qd::qdproto::QdReceiveFrame) + 1);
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
                    if (use_mcu_)
                        batch.push_back({ fb.mcu_timestamp, q });
                    else
                        timeline_.push(rx, std::nullopt, q);
                }
                if (!batch.empty())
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
