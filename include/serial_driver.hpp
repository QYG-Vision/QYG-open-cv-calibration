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
#include <vector>
#include <yaml-cpp/yaml.h>

namespace qd {

/// @brief 用未换算的有效姿态计数估算固件单位，测量不依赖任务选择的单位。
class McuRateMonitor {
public:
    struct Reading {
        double ticks_per_second = 0;
        double pose_hz = 0;
        std::optional<McuTimestampUnit> detected;
        uint64_t duplicates = 0;
        uint64_t out_of_order = 0;
        bool stale = false;
        bool mismatch = false;
    };

    /// @brief 每次收包以本批最后的有效计数结束测量，避免逐帧处理积压包时失真。
    /// @param rx 本次读取完成的单调时间。
    /// @param batch 本批已通过协议和年龄校验、尚未做时间映射的快照。
    /// @param configured 任务选用的计数单位，按主机收包时间对齐时为空。
    /// @return 本任务首次确认单位不匹配时返回 true。
    bool observe(PoseTimeline::Time rx, const std::vector<PoseTimeline::McuPose>& batch,
                 std::optional<McuTimestampUnit> configured);

    /// @brief 读取本任务的计数统计，长时间未更新的速率标记为失效。
    /// @param now 当前单调时间。
    /// @return 最新测量及自任务启动起的累计异常帧数。
    Reading reading(PoseTimeline::Time now) const;

    /// @brief 返回本任务是否已连续两窗检测到错误单位。
    bool mismatch() const { return stats_.mismatch; }

private:
    static constexpr auto TIMEOUT = std::chrono::milliseconds(500);
    Reading stats_;
    PoseTimeline::Time start_{}, last_advance_{};
    std::optional<uint32_t> last_tick_;
    uint32_t start_tick_ = 0, changes_ = 0, backward_tick_ = 0;
    unsigned backwards_ = 0;
    bool mismatch_pending_ = false;
};

} // namespace qd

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

    /// @brief 返回当前任务是否使用 MCU 计数对齐。
    bool uses_mcu_timestamp() const { return use_mcu_; }

    /**
     * @brief 在串口锁内复制最近一帧诊断数据。
     * @param[out] rates 非空时同时复制与本帧对应的计数统计。
     * @return 最近通过协议校验的反馈，尚未收帧时为空。
     */
    std::optional<qd::qdproto::GimbalFeedbackRadians> latest_feedback(
        qd::McuRateMonitor::Reading* rates = nullptr) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (rates) *rates = rate_monitor_.reading(std::chrono::steady_clock::now());
        return feedback_;
    }
    /// @brief 检查本任务是否已确认 MCU 计数与配置单位不匹配。
    bool unit_mismatch() {
        std::lock_guard<std::mutex> lock(mutex_);
        return rate_monitor_.mismatch();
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
    qd::McuRateMonitor rate_monitor_;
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
