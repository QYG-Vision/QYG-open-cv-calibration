#pragma once

#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core/mat.hpp>

#include "backup_manager.hpp"
#include "calibrate.hpp"
#include "config_manager.hpp"
#include "serial_driver.hpp"
#include "time_shift_calibrator.hpp"

namespace qd {

/// @brief 标定任务类型
enum class TaskType {
    intrinsic_calibration,
    intrinsic_validation,
    intrinsic_recalibration,
    handeye_calibration,
    handeye_validation,
    handeye_recalibration,
    timeshift_calibration,
    timeshift_validation,
};

/// @brief 任务运行状态
enum class TaskState {
    idle,
    running,
    computing,
    review_pending,
    succeeded,
    failed,
    stopped,
};

/// @brief 前端可发送的动作指令
enum class TaskAction {
    start,
    stop,
    collect,
    skip,
    compute,
    toggle_auto_collect,
    reset,
    accept_intrinsics,
    reject_intrinsics,
    accept_timeshift,
};

/// @brief 任务状态快照，序列化为 JSON 发送给前端
struct TaskSnapshot {
    std::string task_type;
    std::string state;
    std::string phase;
    int         sample_count = 0;
    int         goodenough_samples = 40;
    bool        auto_collect = false;
    bool        calibration_done = false;
    std::string result_path;
    std::string backup_path;
    double      reprojection_error = 0.0;
    bool        has_new_intrinsics = false;
    std::string new_camera_matrix_json;
    std::string new_distort_coeffs_json;
    std::string old_camera_matrix_json;
    std::string old_distort_coeffs_json;
    std::string error_message;
    std::vector<std::string> allowed_actions;

    /// 自动采集覆盖度 [0-1] x4
    std::vector<double> auto_progress;

    // 串口状态
    bool serial_required = false;
    bool serial_enabled = false;
    std::string serial_status = "closed";
    std::string serial_error_message;
    std::optional<qd::qdproto::GimbalFeedbackRadians> feedback;
    McuTimestampUnit feedback_unit = McuTimestampUnit::Microseconds;
    bool use_mcu_timestamp = false;
    McuRateMonitor::Reading rates;

    // 时间偏移标定和独立验证共用的实时数据。
    calibrate::MotionProgress motion;
    std::optional<calibrate::TimeShiftResult> timing_result;
    std::optional<double> candidate_ms;
    double current_ms = 0;

    std::string to_json() const;
};

/// @brief 统一标定任务控制器
/// @details 管理标定流程状态机，提供 process_frame 驱动循环，
///          通过 handle_action 接收前端指令。
class TaskController {
public:
    /// @param config_path 配置文件路径
    /// @param repo_root   仓库根目录
    TaskController(const std::string& config_path,
                   const std::string& repo_root);

    /// @brief 设置设备是否为 IMG 模式
    void set_image_mode(bool v) { image_mode_ = v; }

    /// @brief 设置串口驱动 (手眼任务需要)
    void set_serial(std::unique_ptr<Serial_driver> serial);

    /// @brief 判断是否为手眼类任务
    static bool is_handeye_task(TaskType type);

    /// @brief 启动指定任务
    /// @return 错误信息，空字符串表示成功
    std::string start_task(TaskType type);

    /// @brief 停止当前任务
    void stop_task();

    /// @brief 处理前端动作指令
    /// @return 操作结果描述
    std::string handle_action(TaskAction action);

    /// @brief HTTP 线程只提交命令；主线程调用 drain_commands 执行。
    void enqueue_start(TaskType type);
    void enqueue_stop();
    void enqueue_action(TaskAction action);
    void drain_commands();

    /// @brief 处理并绘制一帧，包含 review_pending 阶段的误差覆盖层。
    void render_frame(cv::Mat& img,
                      const std::chrono::steady_clock::time_point& timestamp,
                      bool manual_collect = false);

    /// @brief 主线程发布不可变的状态副本供 HTTP 线程读取。
    void publish_snapshot();

    /// @brief 每帧处理：驱动当前任务逻辑
    /// @param img            原始图像
    /// @param timestamp      帧时间戳
    /// @param manual_collect 是否手动触发采集 (对应键盘 's')
    void process_frame(cv::Mat& img,
                       const std::chrono::steady_clock::time_point& timestamp,
                       bool manual_collect = false);

    /// @brief 获取当前任务快照
    TaskSnapshot snapshot() const;

    /// @brief 获取最近 N 条日志
    std::vector<std::string> recent_logs(size_t n = 50) const;

    /// @brief 当前任务状态
    TaskState state() const { return state_; }

    /// @brief 当前任务类型
    TaskType task_type() const { return task_type_; }

private:
    struct TaskCommand {
        enum class Kind { start, stop, action } kind;
        TaskType task_type = TaskType::intrinsic_calibration;
        TaskAction action = TaskAction::collect;
    };
    void log(const std::string& msg);
    void set_state(TaskState s);
    TaskSnapshot build_snapshot() const;

    void finalize_intrinsic_result();

    /// @brief 计算偏移或检验固定值，只有独立验证改善时允许用户写回。
    void compute_timeshift();

    bool open_serial();
    void close_serial();

    std::string config_path_;
    std::string repo_root_;
    bool        image_mode_ = false;

    std::unique_ptr<calibrate::Calibrate> calibrate_;
    std::unique_ptr<ConfigManager>        config_mgr_;
    std::unique_ptr<BackupManager>        backup_mgr_;
    std::unique_ptr<Serial_driver>        serial_;
    std::unique_ptr<calibrate::TimeShiftCalibrator> timing_;
    calibrate::MotionProgress motion_;
    std::chrono::steady_clock::time_point next_motion_update_ {};
    std::optional<calibrate::TimeShiftResult> timing_result_;
    std::optional<double> candidate_ms_;
    std::string timing_config_;

    std::string serial_status_ = "closed";
    std::string serial_error_message_;

    TaskType  task_type_ = TaskType::intrinsic_calibration;
    std::atomic<TaskState> state_{TaskState::idle};
    std::string phase_;
    std::string result_path_;
    std::string backup_path_;
    std::string error_message_;

    bool calibration_done_ = false;
    bool auto_collect_ = false;
    bool pending_collect_ = false;

    /// 内参确认流：临时保存新标定的内参
    bool        has_new_intrinsics_ = false;
    cv::Matx33d new_camera_matrix_;
    cv::Mat     new_distort_coeffs_;
    cv::Matx33d old_camera_matrix_;
    cv::Mat     old_distort_coeffs_;

    mutable std::mutex mtx_;
    std::deque<std::string> log_buf_;
    mutable std::mutex command_mtx_;
    std::deque<TaskCommand> commands_;
    mutable std::mutex snapshot_mtx_;
    TaskSnapshot published_snapshot_;
    static constexpr size_t kMaxLogLines = 200;
};

} // namespace qd
