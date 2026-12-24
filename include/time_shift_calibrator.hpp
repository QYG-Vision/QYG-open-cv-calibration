#pragma once

#include "calibrate.hpp"
#include "handeye_result.hpp"
#include "pose_timeline.hpp"

#include <deque>
#include <optional>
#include <string>
#include <vector>

namespace qd::calibrate {

/// @brief 同时满足图像检测和姿态覆盖条件的动态采集进度。
struct MotionProgress {
    int frames = 0;
    int turns = 0;
    double duration_s = 0;
    double swing_deg = 0;
    bool board_visible = false;
    bool imu_ready = false;

    /// @brief 返回当前还需完成的动作，空字符串表示可以计算。
    std::string hint() const;
};

/// @brief 同一批图像上固定板中心方向的角度均方根误差，单位为度。
struct TimeShiftResult {
    double shift_ms = 0;
    double zero_deg = 0;
    double current_deg = 0;
    double compensated_deg = 0;
    // 搜索结果仅作复现性检查，验证评分始终使用上次锁定的候选值。
    int best_ms = 0;
    int near_low_ms = 0;
    int near_high_ms = 0;
    double minus_one_deg = 0;
    double plus_one_deg = 0;
    int left_frames = 0;
    int right_frames = 0;
    std::optional<int> left_ms;
    std::optional<int> right_ms;
    double peak_yaw_deg_s = 0;
    double max_interval_error_ms = 0;
    double max_yaw_error_deg = 0;
    std::vector<double> curve_deg;

    /// @brief 返回偏移复现性诊断，空字符串表示未发现明显冲突。
    std::string warning() const;

    /// @brief 判断候选偏移相对当前配置是否有明显改善，供独立验证后决定是否写回。
    bool improved() const;
};

/// @brief 使用固定标定板中心的方向变化估计相机到姿态时间轴的偏移。
class TimeShiftCalibrator {
public:
    using Time = PoseTimeline::Time;

    /// @brief 载入相机内参、标定板参数及当前工作目录下的手眼外参。
    /// @param config_path 工作台正在使用的 YAML 配置路径。
    explicit TimeShiftCalibrator(const std::string& config_path);

    /// @brief 检测并绘制标定板，记录能可靠解算板中心的图像。
    /// @param image 输入输出 BGR 图像。
    /// @param timestamp 原始图像时间，不能预先加上配置偏移。
    void observe(cv::Mat& image, Time timestamp);

    /// @brief 用同一份未补偿的姿态快照筛选所有偏移都能插值的样本。
    /// @param poses 与图像同一主机时钟下的姿态历史。
    /// @return 当前时间窗口的动作进度。
    MotionProgress progress(const PoseTimeline& poses) const;

    /// @brief 求解绝对偏移或在新片段上验证固定偏移，数据不足时抛出异常。
    /// @param poses 未叠加时间偏移的姿态历史。
    /// @param fixed_ms 验证时给出固定值（毫秒），标定时留空。
    /// @return 本次采集在零偏移、原配置和目标偏移下的误差。
    TimeShiftResult evaluate(const PoseTimeline& poses, std::optional<double> fixed_ms) const;

    /// @brief 导出姿态时间轴及同帧补偿前后的世界系方位，供运动平台诊断。
    /// @param prefix 报告文件名前缀。
    /// @param poses 与本次计算一致的姿态快照。
    /// @param shift_ms 固定查询偏移，单位毫秒。
    void save_trace(const std::string& prefix, const PoseTimeline& poses, double shift_ms) const;

    /// @brief 开始新一轮采集，丢弃全部旧图像观测。
    void reset();

    /// @brief 返回启动本次任务时的配置偏移，单位为毫秒。
    double current_ms() const { return current_ms_; }

private:
    struct Sample {
        Time stamp;
        Eigen::Vector3d direction;
    };

    /// @brief 选取搜索区间内有连续姿态的样本，保证各候选值使用相同帧。
    std::vector<Sample> matched(const PoseTimeline& poses) const;

    Paramer board_;
    cv::Matx33d intrinsics_;
    cv::Mat distortion_;
    HandEyeResult handeye_;
    double current_ms_ = 0;
    double sharpness_ = 0;
    bool board_visible_ = false;
    Time latest_{};
    std::deque<Sample> samples_;
};
} // namespace qd::calibrate
