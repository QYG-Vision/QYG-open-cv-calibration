#include "qd_protocol.hpp"
#include "serial_driver.hpp"
#include "uart_transporter.hpp"
#include <cmath>
#include <cstddef>
#include <fmt/core.h>
#include <iostream>
#include <memory>
#include <stdexcept>

Serial_driver::Serial_driver(const std::string& config_path): queue_(5000) {
    auto yaml = YAML::LoadFile(config_path);

    auto port_name = yaml["Serial"]["port_name"].as<std::string>();
    auto baud_rate = yaml["Serial"]["baud_rate"].as<int>();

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
    auto push_pose = [this](double roll, double pitch, double yaw) {
        if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw))
            return;
        const auto timestamp = std::chrono::steady_clock::now();
        const auto q = rpyToQuat(roll, pitch, yaw);
        queue_.push({q, roll, pitch, yaw, timestamp});
    };

    daemon_thread_ = std::thread([this, push_pose]() {
        while (running_) {
            const int recv_len = uart_transporter->read(tmp_buffer_, capacity);
            if (recv_len > 0) {
                qd_parser_.append(tmp_buffer_, static_cast<size_t>(recv_len));
                while (true) {
                    auto frame = qd_parser_.pop_frame();
                    if (!frame.has_value()) break;
                    const auto fb = qd::qdproto::decode_gimbal_feedback(*frame);
                    push_pose(fb.roll_radians, fb.pitch_radians, fb.yaw_radians);
                }
            } else if (recv_len < 0) {
                continue;
            }
        }
    });
    fmt::print("open serial finish \n");
}

Serial_driver::~Serial_driver() {
    running_ = false;
    if (daemon_thread_.joinable())
        daemon_thread_.join();
    if (uart_transporter)
        uart_transporter->close();
}

Eigen::Quaterniond Serial_driver::read(std::chrono::steady_clock::time_point timestamp) {
    if (data_behind_.timestamp < timestamp)
        data_ahead_ = data_behind_;

    while (queue_.pop_for(data_behind_, std::chrono::milliseconds(100))) {
        if (data_behind_.timestamp > timestamp)
            break;
        data_ahead_ = data_behind_;
    }

    if (data_behind_.timestamp <= timestamp)
        return data_ahead_.q.normalized();

    Eigen::Quaterniond q_a = data_ahead_.q.normalized();
    Eigen::Quaterniond q_b = data_behind_.q.normalized();
    auto t_a = data_ahead_.timestamp;
    auto t_b = data_behind_.timestamp;
    auto t_c = timestamp;
    std::chrono::duration<double> t_ab = t_b - t_a;
    std::chrono::duration<double> t_ac = t_c - t_a;

    // 四元数插值
    if (t_ab <= std::chrono::duration<double>::zero())
        return q_b;

    auto k = t_ac / t_ab;
    Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();

    return q_c;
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
