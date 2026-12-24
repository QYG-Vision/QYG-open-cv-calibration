#include <opencv2/imgproc.hpp>
#include "task_controller.hpp"
#include "intrinsic_result_parser.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace qd {

namespace {

/// @brief 判断任务是否需要连续的相机和姿态数据。
bool is_timing_task(TaskType t) {
    return t == TaskType::timeshift_calibration || t == TaskType::timeshift_validation;
}

const char* task_type_str(TaskType t) {
    switch (t) {
        case TaskType::intrinsic_calibration:  return "intrinsic_calibration";
        case TaskType::intrinsic_validation:   return "intrinsic_validation";
        case TaskType::intrinsic_recalibration: return "intrinsic_recalibration";
        case TaskType::handeye_calibration:    return "handeye_calibration";
        case TaskType::handeye_validation:     return "handeye_validation";
        case TaskType::handeye_recalibration:  return "handeye_recalibration";
        case TaskType::timeshift_calibration:  return "timeshift_calibration";
        case TaskType::timeshift_validation:   return "timeshift_validation";
    }
    return "unknown";
}

const char* state_str(TaskState s) {
    switch (s) {
        case TaskState::idle:           return "idle";
        case TaskState::running:        return "running";
        case TaskState::computing:      return "computing";
        case TaskState::review_pending: return "review_pending";
        case TaskState::succeeded:      return "succeeded";
        case TaskState::failed:         return "failed";
        case TaskState::stopped:        return "stopped";
    }
    return "unknown";
}

std::string matx33_to_json(const cv::Matx33d& m) {
    std::ostringstream ss;
    ss << "[" << m(0,0) << ", " << m(0,1) << ", " << m(0,2) << ", "
       << m(1,0) << ", " << m(1,1) << ", " << m(1,2) << ", "
       << m(2,0) << ", " << m(2,1) << ", " << m(2,2) << "]";
    return ss.str();
}

std::string mat_to_json(const cv::Mat& m) {
    if (m.empty()) return "[]";
    std::ostringstream ss;
    ss << "[";
    for (int i = 0; i < m.total(); ++i) {
        if (i > 0) ss << ", ";
        ss << m.at<double>(i);
    }
    ss << "]";
    return ss.str();
}

} // namespace

// ---------------------------------------------------------------------------
// TaskController static helpers
// ---------------------------------------------------------------------------

bool TaskController::is_handeye_task(TaskType type) {
    return type == TaskType::handeye_calibration ||
           type == TaskType::handeye_validation ||
           type == TaskType::handeye_recalibration;
}

// ---------------------------------------------------------------------------
// TaskSnapshot
// ---------------------------------------------------------------------------

std::string TaskSnapshot::to_json() const {
    std::ostringstream js;
    js << "{";
    js << "\"task_type\": \"" << task_type << "\",";
    js << "\"state\": \"" << state << "\",";
    js << "\"phase\": \"" << json_escape(phase) << "\",";
    js << "\"sample_count\": " << sample_count << ",";
    js << "\"goodenough_samples\": " << goodenough_samples << ",";
    js << "\"auto_collect\": " << (auto_collect ? "true" : "false") << ",";
    js << "\"calibration_done\": " << (calibration_done ? "true" : "false") << ",";
    js << "\"geometry_label\": \"" << json_escape(geometry_label) << "\",";
    js << "\"geometry_note\": \"" << json_escape(geometry_note) << "\",";
    js << "\"result_path\": \"" << json_escape(result_path) << "\",";
    js << "\"backup_path\": \"" << json_escape(backup_path) << "\",";
    js << "\"reprojection_error\": " << reprojection_error << ",";
    js << "\"has_new_intrinsics\": " << (has_new_intrinsics ? "true" : "false") << ",";
    js << "\"new_camera_matrix\": " << new_camera_matrix_json << ",";
    js << "\"new_distort_coeffs\": " << new_distort_coeffs_json << ",";
    js << "\"old_camera_matrix\": " << old_camera_matrix_json << ",";
    js << "\"old_distort_coeffs\": " << old_distort_coeffs_json << ",";
    js << "\"error_message\": \"" << json_escape(error_message) << "\",";
    js << "\"allowed_actions\": [";
    for (size_t i = 0; i < allowed_actions.size(); ++i) {
        if (i > 0) js << ", ";
        js << "\"" << allowed_actions[i] << "\"";
    }
    js << "],";
    js << "\"auto_progress\": [";
    for (size_t i = 0; i < auto_progress.size(); ++i) {
        if (i > 0) js << ", ";
        js << auto_progress[i];
    }
    js << "],";
    if (feedback) {
        const auto& fb = *feedback;
        js << "\"feedback\":{\"tick\":" << fb.mcu_timestamp
           << ",\"age\":" << static_cast<unsigned>(fb.yaw_age)
           << ",\"valid\":" << (fb.pose_valid() ? "true" : "false")
           << ",\"roll\":" << fb.roll_radians << ",\"pitch\":" << fb.pitch_radians
           << ",\"yaw\":" << fb.yaw_radians
           << ",\"yaw_rate\":" << fb.yaw_actual_vel_rad_s
           << ",\"pitch_rate\":" << fb.pitch_actual_vel_rad_s << "},";
    }
    js << "\"serial_required\": " << (serial_required ? "true" : "false") << ",";
    js << "\"serial_enabled\": " << (serial_enabled ? "true" : "false") << ",";
    js << "\"serial_status\": \"" << serial_status << "\",";
    js << "\"serial_error_message\": \"" << json_escape(serial_error_message) << "\"";
    js << ",\"timing\":{"
       << "\"current_ms\":" << current_ms
       << ",\"duration_s\":" << motion.duration_s
       << ",\"swing_deg\":" << motion.swing_deg
       << ",\"turns\":" << motion.turns
       << ",\"board_visible\":" << (motion.board_visible ? "true" : "false")
       << ",\"imu_ready\":" << (motion.imu_ready ? "true" : "false")
       << ",\"hint\":" << std::quoted(motion.hint());
    if (candidate_ms) js << ",\"candidate_ms\":" << *candidate_ms;
    js << ",\"leg_path\":\"" << json_escape(leg_path) << "\""
       << ",\"leg_note\":\"" << json_escape(leg_note) << "\"";
    if (leg_seconds) js << ",\"leg_seconds\":" << *leg_seconds;
    if (leg_error_deg) js << ",\"leg_error_deg\":" << *leg_error_deg;
    if (timing_result) {
        const auto& d = *timing_result;
        if (d.left_ms) js << ",\"left_ms\":" << *d.left_ms;
        if (d.right_ms) js << ",\"right_ms\":" << *d.right_ms;
        js << ",\"warning\":\"" << json_escape(d.warning()) << "\""
           << ",\"best_ms\":" << d.best_ms
           << ",\"peak_yaw\":" << d.peak_yaw_deg_s
           << ",\"interval_error\":" << d.max_interval_error_ms
           << ",\"max_yaw_error\":" << d.max_yaw_error_deg
           << ",\"low_ms\":" << d.near_low_ms << ",\"high_ms\":" << d.near_high_ms
           << ",\"minus_deg\":" << d.minus_one_deg << ",\"plus_deg\":" << d.plus_one_deg
           << ",\"timestamp_offset\":" << LegOffset::from_shift(timing_result->shift_ms)
           << ",\"shift_ms\":" << timing_result->shift_ms
           << ",\"zero_deg\":" << timing_result->zero_deg
           << ",\"current_deg\":" << timing_result->current_deg
           << ",\"compensated_deg\":" << timing_result->compensated_deg;
    }
    js << "}";
    js << "}";
    return js.str();
}

// ---------------------------------------------------------------------------
// TaskController
// ---------------------------------------------------------------------------

TaskController::TaskController(const std::string& config_path,
                                 const std::string& repo_root)
    : config_path_(config_path)
    , repo_root_(repo_root)
    , calibrate_(std::make_unique<calibrate::Calibrate>(config_path))
    , config_mgr_(std::make_unique<ConfigManager>(config_path))
    , backup_mgr_(std::make_unique<BackupManager>(repo_root)) {
    auto_collect_ = config_mgr_->get_bool("auto_collect_enabled", false);
    calibrate_->set_auto_collect(auto_collect_);

    // 缓存旧内参
    try {
        auto cfg = YAML::LoadFile(config_path);
        if (cfg["camera_matrix"] && cfg["camera_matrix"].IsSequence()) {
            auto cm = cfg["camera_matrix"];
            for (int i = 0; i < 9; ++i)
                (&old_camera_matrix_(0,0))[i] = cm[i].as<double>();
        }
        if (cfg["distort_coeffs"] && cfg["distort_coeffs"].IsSequence()) {
            old_distort_coeffs_ = cv::Mat(1, 5, CV_64F);
            auto dc = cfg["distort_coeffs"];
            for (int i = 0; i < 5; ++i)
                old_distort_coeffs_.at<double>(i) = dc[i].as<double>();
        }
    } catch (...) {}
    publish_snapshot();
}

void TaskController::enqueue_start(TaskType type) {
    std::lock_guard<std::mutex> lock(command_mtx_);
    commands_.push_back({TaskCommand::Kind::start, type, TaskAction::collect});
}

void TaskController::enqueue_stop() {
    std::lock_guard<std::mutex> lock(command_mtx_);
    commands_.push_back({TaskCommand::Kind::stop});
}

void TaskController::enqueue_action(TaskAction action) {
    std::lock_guard<std::mutex> lock(command_mtx_);
    commands_.push_back({TaskCommand::Kind::action, TaskType::intrinsic_calibration, action});
}

void TaskController::drain_commands() {
    std::deque<TaskCommand> pending;
    {
        std::lock_guard<std::mutex> lock(command_mtx_);
        pending.swap(commands_);
    }
    for (const auto& command : pending) {
        try {
            if (command.kind == TaskCommand::Kind::start) {
                const auto error = start_task(command.task_type);
                if (!error.empty()) log(error);
            } else if (command.kind == TaskCommand::Kind::stop) {
                stop_task();
            } else if (command.action == TaskAction::collect) {
                pending_collect_ = true;
            } else {
                const auto result = handle_action(command.action);
                if (result != "OK" && result != "当前任务不支持重置") log(result);
            }
        } catch (const std::exception& e) {
            error_message_ = e.what();
            set_state(TaskState::failed);
            log("任务执行失败: " + error_message_);
        }
        publish_snapshot();
    }
}

void TaskController::render_frame(cv::Mat& img,
                                  const std::chrono::steady_clock::time_point& timestamp,
                                  bool manual_collect) {
    const bool collect = manual_collect || pending_collect_;
    pending_collect_ = false;
    if (state_ == TaskState::running)
        process_frame(img, timestamp, collect);
    else if (state_ == TaskState::review_pending && !timing_)
        calibrate_->display_error(img);
    publish_snapshot();
}

void TaskController::publish_snapshot() {
    auto next = build_snapshot();
    std::lock_guard<std::mutex> lock(snapshot_mtx_);
    published_snapshot_ = std::move(next);
}

void TaskController::set_serial(std::unique_ptr<Serial_driver> serial) {
    serial_ = std::move(serial);
}

bool TaskController::open_serial() {
    close_serial();

    try {
        serial_ = std::make_unique<Serial_driver>(config_path_);
        serial_status_ = "open";
        serial_error_message_.clear();
        log("串口已打开");
        return true;
    } catch (const std::exception& e) {
        serial_status_ = "failed";
        serial_error_message_ = e.what();
        log(std::string("串口打开失败: ") + e.what());
        return false;
    }
}

void TaskController::close_serial() {
    serial_.reset();
    serial_status_ = "closed";
    serial_error_message_.clear();
}

void TaskController::log(const std::string& msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    log_buf_.push_back(msg);
    while (log_buf_.size() > kMaxLogLines)
        log_buf_.pop_front();
    std::cout << "[Workbench] " << msg << std::endl;
}

void TaskController::set_state(TaskState s) {
    state_ = s;
    log(std::string("状态: ") + state_str(s));
}

std::vector<std::string> TaskController::recent_logs(size_t n) const {
    std::lock_guard<std::mutex> lock(mtx_);
    std::vector<std::string> out;
    size_t start = (log_buf_.size() > n) ? (log_buf_.size() - n) : 0;
    for (size_t i = start; i < log_buf_.size(); ++i)
        out.push_back(log_buf_[i]);
    return out;
}

// ---------------------------------------------------------------------------
// start / stop
// ---------------------------------------------------------------------------

std::string TaskController::start_task(TaskType type) {
    if (state_ != TaskState::idle &&
        state_ != TaskState::succeeded &&
        state_ != TaskState::failed &&
        state_ != TaskState::stopped &&
        (state_ != TaskState::review_pending || timing_)) {
        return "当前有任务正在运行，请先停止";
    }

    if (type != TaskType::timeshift_validation) {
        candidate_ms_.reset();
        candidate_warning_.clear();
    }
    timing_.reset();
    motion_ = {};
    timing_result_.reset();
    geometry_.clear();
    geometry_label_.clear();
    geometry_note_.clear();
    leg_.reset();
    leg_note_.clear();
    leg_error_deg_.reset();
    leg_improved_ = false;
    phase_.clear();
    close_serial();

    // 处理重标定备份
    if (type == TaskType::intrinsic_recalibration) {
        auto save_path = config_mgr_->get_string("camera_calib_save_path",
                                                  "./camera_calib_images");
        backup_path_ = backup_mgr_->backup_intrinsic("camera_calibration.yaml",
                                                      save_path);
        type = TaskType::intrinsic_calibration;
    } else if (type == TaskType::handeye_recalibration) {
        auto save_path = config_mgr_->get_string("handeye_calib_save_path",
                                                  "./handeye_calib_data");
        backup_path_ = backup_mgr_->backup_handeye("handeye_calibration.yaml",
                                                    save_path);
        type = TaskType::handeye_calibration;
    }

    task_type_ = type;
    calibration_done_ = false;
    has_new_intrinsics_ = false;
    error_message_.clear();
    result_path_.clear();

    // 重新创建 calibrate 实例以确保干净状态
    calibrate_ = std::make_unique<calibrate::Calibrate>(config_path_);
    calibrate_->set_auto_collect(auto_collect_);

    // Validate the result before opening serial or advertising a running task.
    if (type == TaskType::handeye_validation &&
        !calibrate_->load_handeye_calibration("handeye_calibration.yaml")) {
        error_message_ = "无法加载 handeye_calibration.yaml：请重新计算并检查结果格式、坐标系和单位";
        set_state(TaskState::failed);
        return error_message_;
    }

    if (is_timing_task(type)) {
        try {
            if (image_mode_) throw std::runtime_error("请接入实时相机并重启工作台");
            auto next = std::make_unique<calibrate::TimeShiftCalibrator>(config_path_);
            const auto config = config_mgr_->to_json() +
                                YAML::Dump(YAML::LoadFile("handeye_calibration.yaml"));
            if (candidate_ms_ && timing_config_ != config) {
                candidate_ms_.reset();
                throw std::runtime_error("配置或外参已变化，请重新进行动态时间偏移标定");
            }
            timing_config_ = config;
            timing_ = std::move(next);
        } catch (const std::exception& e) {
            set_state(TaskState::failed);
            error_message_ = e.what();
            return error_message_;
        }
    }

    if (is_handeye_task(type) || timing_) {
        if (!open_serial()) {
            error_message_ = "串口打开失败: " + serial_error_message_;
            set_state(TaskState::failed);
            return error_message_;
        }
    }

    set_state(TaskState::running);

    switch (type) {
        case TaskType::intrinsic_calibration:
            phase_ = "采集标定图像";
            log("内参标定任务已启动");
            break;
        case TaskType::intrinsic_validation:
            phase_ = "重投影误差验证";
            log("内参验证任务已启动");
            break;
        case TaskType::handeye_calibration:
            phase_ = "采集手眼标定数据";
            log("手眼标定任务已启动");
            break;
        case TaskType::handeye_validation:
            phase_ = "手眼标定验证";
            log("手眼验证任务已启动");
            break;
        case TaskType::timeshift_calibration:
            phase_ = "采集动态标定数据";
            break;
        case TaskType::timeshift_validation:
            phase_ = candidate_ms_ ? "独立验证候选偏移" : "验证当前配置偏移";
            break;
        default:
            break;
    }

    return "";
}

void TaskController::stop_task() {
    if (state_ == TaskState::idle) return;
    geometry_.clear();
    geometry_label_.clear();
    geometry_note_.clear();
    set_state(TaskState::stopped);
    if (timing_) {
        phase_ = "已停止，配置未修改";
        candidate_ms_.reset();
    }
    if (is_handeye_task(task_type_) || timing_)
        close_serial();
    log("任务已停止");
}

// ---------------------------------------------------------------------------
// handle_action
// ---------------------------------------------------------------------------

std::string TaskController::handle_action(TaskAction action) {
    switch (action) {
        case TaskAction::toggle_auto_collect:
            auto_collect_ = !auto_collect_;
            calibrate_->set_auto_collect(auto_collect_);
            log(auto_collect_ ? "自动采集已开启" : "自动采集已关闭");
            return auto_collect_ ? "自动采集已开启" : "自动采集已关闭";

        case TaskAction::compute:
            if (state_ != TaskState::running) return "当前状态不允许计算";
            if (timing_) {
                compute_timeshift();
                return "OK";
            }

            set_state(TaskState::computing);
            phase_ = "正在计算...";
            publish_snapshot();

            if (task_type_ == TaskType::intrinsic_calibration) {
                bool ok = calibrate_->calibrate_camera();
                if (ok) {
                    finalize_intrinsic_result();
                } else {
                    set_state(TaskState::failed);
                    error_message_ = "内参标定失败：数据不足或计算错误";
                    log(error_message_);
                }
            } else if (task_type_ == TaskType::handeye_calibration) {
                calibrate_->calibrate_handeye();
                result_path_ = "handeye_calibration.yaml";
                set_state(TaskState::succeeded);
                phase_ = "手眼标定完成";
                prepare_geometry();
                log("手眼标定已完成，结果保存至 handeye_calibration.yaml");
            }
            return "OK";

        case TaskAction::accept_leg_geometry: {
            if (geometry_.empty() || (state_ != TaskState::succeeded &&
                                      state_ != TaskState::review_pending))
                return "没有已核对的轮腿写入计划";
            const bool combined = task_type_ == TaskType::timeshift_validation;
            if (combined && (!candidate_ms_ || !timing_result_ || !leg_ ||
                (!leg_improved_ && leg_->seconds != LegOffset::from_shift(*candidate_ms_)) ||
                timing_config_ != config_mgr_->to_json() +
                                  YAML::Dump(YAML::LoadFile("handeye_calibration.yaml"))))
                return "配置已变化，请重新验证";
            const auto current = LegFile::geometry(leg_path_, config_path_,
                combined || task_type_ == TaskType::intrinsic_calibration,
                combined || task_type_ == TaskType::handeye_calibration);
            for (size_t i = 0; i < current.size(); ++i) {
                if (geometry_.at(i).path != current[i].path ||
                    geometry_.at(i).updated != current[i].updated)
                    throw std::runtime_error("标定结果或轮腿配置已变化，请重新核对");
            }
            if (combined && LegOffset::load(leg_path_).original != leg_->original)
                throw std::runtime_error("串口配置已变化，请重新验证");
            backup_path_ = LegFile::commit(geometry_);
            geometry_note_ = "写入成功，备份文件 " + backup_path_;
            geometry_.clear();
            geometry_label_.clear();
            candidate_ms_.reset();
            leg_improved_ = false;
            leg_note_.clear();
            phase_ = "轮腿配置已更新，请重启使用这些配置的节点";
            log(phase_);
            set_state(TaskState::succeeded);
            return "OK";
        }

        case TaskAction::accept_leg_offset:
        case TaskAction::accept_timeshift: {
            const bool write_leg = action == TaskAction::accept_leg_offset;
            if (task_type_ != TaskType::timeshift_validation || state_ != TaskState::review_pending ||
                !candidate_ms_ || !timing_result_ || *candidate_ms_ != timing_result_->shift_ms ||
                (write_leg ? !leg_ || !leg_improved_ : !timing_result_->improved()))
                return "请先独立验证候选偏移";
            if (timing_config_ != config_mgr_->to_json() +
                                  YAML::Dump(YAML::LoadFile("handeye_calibration.yaml")))
                throw std::runtime_error("配置或外参已变化，请重新标定");
            geometry_.clear();
            geometry_label_.clear();
            geometry_note_.clear();
            if (write_leg) {
                backup_path_ = leg_->write(*candidate_ms_);
                error_message_.clear();
                phase_ = "已写入轮腿 timestamp_offset，请重启使用该配置的串口节点";
                leg_note_ = "已备份到 " + backup_path_;
                leg_improved_ = false;
                candidate_ms_.reset();
                set_state(TaskState::succeeded);
                return "OK";
            }
            std::ostringstream update;
            update << "{\"Serial\":{\"timeshift_cam_imu\":"
                   << std::setprecision(17) << *candidate_ms_ / 1000.0 << "}}";
            if (!config_mgr_->update_from_json(update.str(), error_message_))
                return error_message_;
            error_message_.clear();
            phase_ = "偏移已写入，下一次任务生效";
            candidate_ms_.reset();
            set_state(TaskState::succeeded);
            return "OK";
        }

        case TaskAction::accept_intrinsics:
            if (state_ != TaskState::review_pending) return "当前不在确认状态";
            if (!has_new_intrinsics_) return "没有待确认的内参结果";
            {
                // 写回 config/calibration.yaml
                try {
                    YAML::Node cfg = YAML::LoadFile(config_path_);
                    YAML::Node cm;
                    for (int i = 0; i < 9; ++i)
                        cm.push_back((&new_camera_matrix_(0,0))[i]);
                    cfg["camera_matrix"] = cm;

                    YAML::Node dc;
                    for (int i = 0; i < 5; ++i)
                        dc.push_back(new_distort_coeffs_.at<double>(i));
                    cfg["distort_coeffs"] = dc;

                    std::ofstream fout(config_path_);
                    fout << cfg;
                    fout.close();
                    if (!fout)
                        throw std::runtime_error("写入配置文件失败: " + config_path_);

                    // 同步到 calibrate
                    calibrate_->sync_validation_intrinsics_from_calibration();
                    // 重新加载 calibrate
                    calibrate_ = std::make_unique<calibrate::Calibrate>(config_path_);
                    calibrate_->set_auto_collect(auto_collect_);

                    set_state(TaskState::succeeded);
                    phase_ = "内参已写回配置";
                    prepare_geometry();
                    log("新内参已写回 config/calibration.yaml");
                    return "内参已写回配置";
                } catch (const std::exception& e) {
                    error_message_ = std::string("写回配置失败: ") + e.what();
                    log(error_message_);
                    return error_message_;
                }
            }

        case TaskAction::reject_intrinsics:
            if (state_ != TaskState::review_pending || timing_) return "当前不在内参确认状态";
            // 保留 camera_calibration.yaml 但不修改 config
            set_state(TaskState::succeeded);
            phase_ = "内参已保存但未写回配置";
            log("用户放弃写回，camera_calibration.yaml 已保留但 config 未修改");
            return "已放弃写回，结果文件已保留";

        case TaskAction::reset:
            if (timing_ && state_ == TaskState::running) {
                timing_->reset();
                motion_ = {};
                error_message_.clear();
                return "动态样本已清空";
            }
            if (task_type_ == TaskType::handeye_validation) {
                calibrate_->reset_validation_stats();
                log("验证统计已重置");
                return "统计已重置";
            }
            return "当前任务不支持重置";

        default:
            return "OK";
    }
}

// ---------------------------------------------------------------------------
// process_frame
// ---------------------------------------------------------------------------

void TaskController::process_frame(
    cv::Mat& img,
    const std::chrono::steady_clock::time_point& timestamp,
    bool manual_collect) {
    if (state_ != TaskState::running && state_ != TaskState::review_pending)
        return;

    switch (task_type_) {
        case TaskType::timeshift_calibration:
        case TaskType::timeshift_validation:
            if (serial_ && timing_ && state_ == TaskState::running) {
                try {
                    timing_->observe(img, timestamp);
                    motion_ = timing_->progress(serial_->pose_history());
                } catch (const std::exception& e) {
                    error_message_ = e.what();
                    close_serial();
                    set_state(TaskState::failed);
                }
            }
            break;
        case TaskType::intrinsic_calibration:
            calibrate_->collect_camera(img, manual_collect);
            break;
        case TaskType::intrinsic_validation:
            calibrate_->display_error(img);
            break;
        case TaskType::handeye_calibration:
            if (serial_) {
                auto q = serial_->read_aligned(timestamp);
                if (!q) {
                    cv::putText(img, "IMU sync unavailable", {20, 40}, cv::FONT_HERSHEY_SIMPLEX,
                                0.8, cv::Scalar(0, 0, 255), 2);
                    break;
                }
                calibrate_->collect_handeye(img, *q, manual_collect);
                calibrate_->display_rpy(img, *q);
            }
            break;
        case TaskType::handeye_validation:
            if (serial_) {
                auto q = serial_->read_aligned(timestamp);
                if (!q) {
                    cv::putText(img, "IMU sync unavailable", {20, 40}, cv::FONT_HERSHEY_SIMPLEX,
                                0.8, cv::Scalar(0, 0, 255), 2);
                    break;
                }
                calibrate_->validate_handeye(img, *q);
            }
            break;
        default:
            break;
    }
}

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------

void TaskController::prepare_geometry() {
    if (leg_path_.empty()) return;
    const bool combined = task_type_ == TaskType::timeshift_validation;
    const bool camera = combined || task_type_ == TaskType::intrinsic_calibration;
    const bool handeye = combined || task_type_ == TaskType::handeye_calibration;
    try {
        geometry_ = LegFile::geometry(leg_path_, config_path_, camera, handeye);
        if (combined && leg_improved_) geometry_.push_back(leg_->prepare(*candidate_ms_));
        geometry_label_ = combined ? (leg_improved_ ? "写入轮腿内参、外参与时间偏移"
                                                     : "写入轮腿内外参（偏移已一致）")
                                   : (camera ? "写入轮腿主相机内参" : "写入轮腿主相机外参");
        geometry_note_ = "主相机 6 mm，备份后更新";
        for (const auto& file : geometry_) geometry_note_ += " " + file.path;
    } catch (const std::exception& e) {
        geometry_.clear();
        geometry_note_ = std::string("轮腿内外参未写入，") + e.what();
    }
}

void TaskController::compute_timeshift() {
    if (!serial_) return;
    const auto poses = serial_->pose_history();
    motion_ = timing_->progress(poses);
    if (!motion_.hint().empty()) {
        log(motion_.hint());
        return;
    }
    const bool validation = task_type_ == TaskType::timeshift_validation;
    set_state(TaskState::computing);
    phase_ = validation ? "正在比较误差" : "正在搜索时间偏移";
    publish_snapshot();
    close_serial();
    const auto fixed = candidate_ms_.value_or(timing_->current_ms());
    calibrate::TimeShiftResult result;
    try {
        result = timing_->evaluate(poses, validation ? std::optional<double>(fixed)
                                                      : std::nullopt);
    } catch (const std::exception& e) {
        phase_ = "请重新采集";
        error_message_ = e.what();
        set_state(TaskState::failed);
        log(error_message_);
        return;
    }
    // 轮腿文件与工作台的旧值可能不同，必须用同一段独立数据分别验收。
    if (validation && candidate_ms_ && !leg_path_.empty()) {
        try {
            const auto cfg = YAML::LoadFile(config_path_);
            if (cfg["device"].as<std::string>() != "HIK")
                throw std::runtime_error("轮腿时间偏移需用实车海康相机验证");
            if (!cfg["Serial"]["use_mcu_timestamp"].as<bool>(false))
                throw std::runtime_error("写入轮腿前需启用 MCU 采样时间并重新标定");
            leg_ = LegOffset::load(leg_path_);
            const auto baseline = timing_->evaluate(poses, -1000.0 * leg_->seconds);
            leg_error_deg_ = baseline.compensated_deg;
            auto comparison = result;
            comparison.current_deg = *leg_error_deg_;
            leg_improved_ = leg_->seconds != LegOffset::from_shift(result.shift_ms) &&
                            comparison.improved() && candidate_warning_.empty() &&
                            result.warning().empty();
            if (!candidate_warning_.empty())
                leg_note_ = "首次采集需复核：" + candidate_warning_;
            else if (!result.warning().empty())
                leg_note_ = "独立复测存在疑点，暂不写轮腿";
            else if (leg_->seconds == LegOffset::from_shift(result.shift_ms))
                leg_note_ = "轮腿已配置该值，无需写入";
            else if (!leg_improved_)
                leg_note_ = "相对轮腿现值改善不足，保留原值";
        } catch (const std::exception& e) {
            leg_note_ = e.what();
        }
    }
    // 配置差异只提示，不从半曝光之差推算时间补偿。
    if (leg_) {
        try {
            const auto params = std::filesystem::path(leg_->path).parent_path();
            const auto driver = YAML::LoadFile((params / "camera_driver_params.yaml").string());
            const auto info = YAML::LoadFile((params.parent_path() / "camera_info.yaml").string());
            const auto local = YAML::LoadFile(config_path_);
            const double exposure = local["HIK"]["exposure_time"].as<double>();
            const double runtime = driver["camera_6mm"]["exposure_time"].as<double>();
            if (runtime != exposure) {
                std::ostringstream note;
                note << " 标定曝光 " << exposure << " µs，轮腿配置 " << runtime
                     << " µs，请按实车曝光复测。";
                leg_note_ += note.str();
            }
            if (local["camera_matrix"].as<std::vector<double>>() !=
                    info["camera_matrix"]["data"].as<std::vector<double>>() ||
                local["distort_coeffs"].as<std::vector<double>>() !=
                    info["distortion_coefficients"]["data"].as<std::vector<double>>())
                leg_note_ += " 轮腿现有内参或畸变与本次标定配置不同。";
        } catch (const std::exception&) {
            leg_note_ += " 无法核对轮腿主相机的曝光和内参。";
        }
    }
    const std::string path = validation ? "timeshift_validation.yaml" : "timeshift_calibration.yaml";
    YAML::Node report;
    timing_->save_trace(task_type_str(task_type_), poses, result.shift_ms);
    report["stage"] = task_type_str(task_type_);
    report["best_query_ms"] = result.best_ms;
    report["diagnostic"] = result.warning();
    if (validation && candidate_ms_) report["calibration_warning"] = candidate_warning_;
    report["leg_note"] = leg_note_;
    const auto config = YAML::LoadFile(config_path_);
    report["device"] = config["device"].as<std::string>();
    report["use_mcu_timestamp"] = config["Serial"]["use_mcu_timestamp"].as<bool>(false);
    if (config["device"].as<std::string>() == "HIK")
        report["exposure_us"] = config["HIK"]["exposure_time"].as<double>();
    report["near_min_1pct_low_ms"] = result.near_low_ms;
    report["near_min_1pct_high_ms"] = result.near_high_ms;
    report["query_minus_1ms_rmse_deg"] = result.minus_one_deg;
    report["query_plus_1ms_rmse_deg"] = result.plus_one_deg;
    report["peak_yaw_deg_s"] = result.peak_yaw_deg_s;
    report["max_interval_error_ms"] = result.max_interval_error_ms;
    report["max_yaw_error_deg"] = result.max_yaw_error_deg;
    report["left_frames"] = result.left_frames;
    report["right_frames"] = result.right_frames;
    if (result.left_ms) report["left_query_ms"] = *result.left_ms;
    if (result.right_ms) report["right_query_ms"] = *result.right_ms;
    report["curve_start_query_ms"] = -60;
    report["curve_step_ms"] = 1;
    report["rmse_curve_deg"] = result.curve_deg;
    report["timeshift_cam_imu"] = result.shift_ms / 1000.0;
    report["timestamp_offset"] = LegOffset::from_shift(result.shift_ms);
    report["leg_write_eligible"] = leg_improved_;
    if (leg_) report["leg_previous_offset_s"] = leg_->seconds;
    if (leg_error_deg_) report["leg_previous_rmse_deg"] = *leg_error_deg_;
    report["previous_shift_s"] = timing_->current_ms() / 1000.0;
    report["frames"] = motion_.frames;
    report["duration_s"] = motion_.duration_s;
    report["turns"] = motion_.turns;
    report["swing_deg"] = motion_.swing_deg;
    report["zero_rmse_deg"] = result.zero_deg;
    report["previous_rmse_deg"] = result.current_deg;
    report["compensated_rmse_deg"] = result.compensated_deg;
    std::ofstream output(path);
    output << report;
    output.close();
    if (!output) throw std::runtime_error("无法保存 " + path);

    if (validation && candidate_ms_ && leg_ && leg_error_deg_ &&
        candidate_warning_.empty() && result.warning().empty() &&
        (leg_improved_ || leg_->seconds == LegOffset::from_shift(result.shift_ms)))
        prepare_geometry();
    timing_result_ = result;
    result_path_ = path;
    calibration_done_ = true;
    if (!validation) {
        candidate_ms_ = result.shift_ms;
        candidate_warning_ = result.warning();
        phase_ = "偏移已估计，请换一段动作验证";
    } else if (candidate_ms_ && (result.improved() || leg_improved_)) {
        phase_ = "补偿误差改善，请核对复测结果";
        set_state(TaskState::review_pending);
        return;
    } else if (candidate_ms_) {
        phase_ = "验证结束，保留原配置";
    } else {
        phase_ = "当前偏移验证完成";
    }
    set_state(TaskState::succeeded);
}

void TaskController::finalize_intrinsic_result() {
    std::string error;
    try {
        has_new_intrinsics_ = parse_intrinsic_result(
            YAML::LoadFile("camera_calibration.yaml"), new_camera_matrix_,
            new_distort_coeffs_, error);
    } catch (const std::exception& e) {
        has_new_intrinsics_ = false;
        error = e.what();
    }
    if (!has_new_intrinsics_)
        log("警告: 无法解析新内参: " + error);

    // 同步新内参到 calibrate 以便重投影显示
    if (has_new_intrinsics_) {
        calibrate_->sync_validation_intrinsics_from_calibration();
    }

    result_path_ = "camera_calibration.yaml";
    set_state(TaskState::review_pending);
    phase_ = "等待确认 - 请查看重投影误差后决定";
    log("内参标定完成，进入重投影检验确认阶段");
}

TaskSnapshot TaskController::snapshot() const {
    std::lock_guard<std::mutex> lock(snapshot_mtx_);
    return published_snapshot_;
}

TaskSnapshot TaskController::build_snapshot() const {
    TaskSnapshot snap;
    snap.task_type = task_type_str(task_type_);
    snap.state = state_str(state_);
    snap.phase = phase_;
    snap.geometry_label = geometry_label_;
    snap.geometry_note = geometry_note_;
    snap.auto_collect = task_type_ == TaskType::intrinsic_calibration && auto_collect_;
    snap.calibration_done = calibration_done_;
    snap.result_path = result_path_;
    snap.backup_path = backup_path_;
    snap.error_message = error_message_;
    snap.serial_required = is_handeye_task(task_type_) || is_timing_task(task_type_);
    snap.serial_enabled = (serial_ != nullptr);
    snap.serial_status = serial_status_;
    if (serial_) snap.feedback = serial_->latest_feedback();
    snap.serial_error_message = serial_error_message_;
    snap.has_new_intrinsics = has_new_intrinsics_;
    snap.new_camera_matrix_json = has_new_intrinsics_ ? matx33_to_json(new_camera_matrix_) : "[]";
    snap.new_distort_coeffs_json = has_new_intrinsics_ ? mat_to_json(new_distort_coeffs_) : "[]";
    snap.old_camera_matrix_json = matx33_to_json(old_camera_matrix_);
    snap.old_distort_coeffs_json = mat_to_json(old_distort_coeffs_);

    snap.sample_count = task_type_ == TaskType::handeye_calibration
        ? calibrate_->collected_handeye_count() : calibrate_->collected_camera_count();
    if (timing_) {
        snap.motion = motion_;
        snap.timing_result = timing_result_;
        snap.candidate_ms = candidate_ms_;
        snap.current_ms = timing_->current_ms();
        snap.leg_path = leg_ ? leg_->path : leg_path_;
        snap.leg_note = leg_note_;
        if (leg_) snap.leg_seconds = leg_->seconds;
        snap.leg_error_deg = leg_error_deg_;
        snap.sample_count = motion_.frames;
    }

    // 允许的动作
    switch (state_) {
        case TaskState::idle:
            snap.allowed_actions = {"start"};
            break;
        case TaskState::running:
            if (timing_) {
                snap.allowed_actions = {"stop", "reset"};
                if (motion_.hint().empty()) snap.allowed_actions.push_back("compute");
            } else if (task_type_ == TaskType::intrinsic_calibration) {
                snap.allowed_actions = {"stop", "collect", "compute",
                                         "toggle_auto_collect"};
                if (image_mode_)
                    snap.allowed_actions.push_back("skip");
            } else if (task_type_ == TaskType::handeye_calibration) {
                snap.allowed_actions = {"stop", "collect", "compute"};
            } else if (task_type_ == TaskType::handeye_validation) {
                snap.allowed_actions = {"stop", "reset"};
            } else {
                snap.allowed_actions = {"stop"};
            }
            break;
        case TaskState::review_pending:
            if (timing_) {
                snap.allowed_actions = {"stop"};
                if (timing_result_ && timing_result_->improved())
                    snap.allowed_actions.push_back("accept_timeshift");
                if (leg_improved_) snap.allowed_actions.push_back("accept_leg_offset");
            } else {
                snap.allowed_actions = {"accept_intrinsics", "reject_intrinsics"};
            }
            break;
        case TaskState::succeeded:
        case TaskState::failed:
        case TaskState::stopped:
            snap.allowed_actions = {"start"};
            break;
        default:
            break;
    }

    if (!geometry_.empty() && (state_ == TaskState::succeeded || state_ == TaskState::review_pending))
        snap.allowed_actions.push_back("accept_leg_geometry");
    snap.auto_progress = {0, 0, 0, 0}; // TODO: wire from AutoCollector progress

    return snap;
}

} // namespace qd
