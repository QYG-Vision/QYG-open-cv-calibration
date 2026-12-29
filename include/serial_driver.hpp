#pragma once

#include "qd_protocol.hpp"
#include "pose_timeline.hpp"
#include <mutex>
#include <condition_variable>
#include "uart_transporter.hpp"
#include <Eigen/Dense>
#include <atomic>
#include <chrono>
#include <fmt/core.h>
#include <memory>
#include <thread>
#include <yaml-cpp/yaml.h>

/**
 * @brief 串口 IMU 数据读取与插值
 */
class Serial_driver {
public:
    /**
     * @brief 构造并打开串口
     * @param config_path YAML 配置文件路径
     */
    Serial_driver(const std::string& config_path);
    /**
     * @brief 析构并停止读取线程
     */
    ~Serial_driver();
    /**
     * @brief 根据目标时间戳读取姿态（四元数球面插值 SLERP）
     * @param timestamp 目标时间戳
     * @return Eigen::Quaterniond 四元数姿态，缺样时回退至最新姿态或单位四元数
     */
    Eigen::Quaterniond read(std::chrono::steady_clock::time_point timestamp);
    /// @brief 按相机时刻加 Kalibr 偏移查询。无有效插值时返回空。
    std::optional<Eigen::Quaterniond> read_aligned(qd::PoseTimeline::Time timestamp);
    /// @brief 在串口锁内复制未叠加配置偏移的姿态历史。
    /// @return 同一时间基准下的姿态快照，供动态标定在锁外重复查询。
    qd::PoseTimeline pose_history();

    /// @brief 返回启动串口时确定的采样计数单位。
    qd::McuTimestampUnit timestamp_unit() const { return timeline_.unit(); }

    /**
     * @brief 在串口锁内复制最近一帧诊断数据。
     * @return 最近通过协议校验的反馈，尚未收帧时为空。
     */
    std::optional<qd::qdproto::GimbalFeedbackRadians> latest_feedback() {
        std::lock_guard<std::mutex> lock(mutex_);
        return feedback_;
    }
    /**
     * @brief 欧拉角转四元数（弧度制，与主工程 TF 同号）
     * @param roll 横滚角（rad）
     * @param pitch 俯仰角（rad，向下为正）
     * @param yaw 偏航角（rad，向左为正）
     * @return Eigen::Quaterniond 归一化四元数
     */
    Eigen::Quaterniond rpyToQuat(double roll, double pitch, double yaw);

private:
    qd::PoseTimeline timeline_;
    std::optional<qd::qdproto::GimbalFeedbackRadians> feedback_;
    std::mutex mutex_;
    std::condition_variable ready_;
    bool use_mcu_{};
    std::chrono::steady_clock::duration shift_{};
    uint8_t tmp_buffer_[256];

    std::unique_ptr<UartTransporter> uart_transporter;
    qd::qdproto::QdStreamParser qd_parser_;
    std::thread daemon_thread_;
    std::atomic<bool> running_ { true };
};
