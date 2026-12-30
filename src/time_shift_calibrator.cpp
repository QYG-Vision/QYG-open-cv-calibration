#include "time_shift_calibrator.hpp"

#include <algorithm>
#include <cmath>
#include <fmt/core.h>
#include <stdexcept>

namespace qd::calibrate {
using namespace std::chrono_literals;
namespace {
constexpr auto SEARCH_LIMIT = 60ms;
constexpr double TO_DEG = 180.0 / CV_PI;

/// @brief 在单轴上统计摆幅和换向，回退至少 2° 才计作一次换向。
struct Swing {
    double low;
    double high;
    double peak;
    int direction = 0;
    int turns = 0;

    explicit Swing(double initial): low(initial), high(initial), peak(initial) {}

    void update(double angle) {
        low = std::min(low, angle);
        high = std::max(high, angle);
        if ((direction >= 0 && angle <= peak - 2) || (direction <= 0 && angle >= peak + 2)) {
            if (direction != 0) ++turns;
            direction = angle > peak ? 1 : -1;
            peak = angle;
        } else if ((angle - peak) * direction > 0) {
            peak = angle;
        }
    }
};
} // namespace

std::string MotionProgress::hint() const {
    if (!imu_ready) return "等待连续姿态。检查串口、姿态发布时间戳和反馈频率";
    if (!board.detected) return "未检测到整板。检查标定板是否完整入镜、照明是否均匀";
    if (!board.accepted) return board.rejection;
    if (swing_deg < 6) return "左右摆动云台，让总摆幅达到 6°，保持整块板可见";
    if (turns < 3) return "在当前有效时段内至少换向 3 次。左右各约 5°，每秒往返一次";
    if (frames < 30 || duration_s < 4) return "继续往复，采满 4 秒且至少 30 帧";
    return {};
}

bool TimeShiftResult::improved() const {
    return compensated_deg < current_deg * 0.95 && compensated_deg <= zero_deg;
}

TimeShiftCalibrator::TimeShiftCalibrator(const std::string& config_path): board_(config_path) {
    const auto cfg = YAML::LoadFile(config_path);
    if (cfg["device"].as<std::string>() == "IMG")
        throw std::runtime_error("动态标定需要实时相机，请切换设备并重启工作台");
    const auto camera = cfg["camera_matrix"].as<std::vector<double>>();
    const auto distortion = cfg["distort_coeffs"].as<std::vector<double>>();
    if (camera.size() != 9 || camera[0] <= 0 || camera[4] <= 0 || distortion.empty())
        throw std::runtime_error("请先完成内参标定并确认写回");
    intrinsics_ = cv::Matx33d(camera.data());
    distortion_ = cv::Mat(distortion).clone();
    sharpness_ = cfg["auto_collect_sharpness_threshold"].as<double>(0);
    current_ms_ = cfg["Serial"]["timeshift_cam_imu"].as<double>(0) * 1000;
    if (!std::isfinite(current_ms_) || std::abs(current_ms_) > SEARCH_LIMIT.count())
        throw std::runtime_error("当前偏移超出 ±60 ms，请核对高级配置中的偏移单位（秒）");
    try {
        handeye_ = decode_handeye_result(YAML::LoadFile("handeye_calibration.yaml"));
    } catch (const std::exception&) {
        throw std::runtime_error("请先完成手眼标定并检查 handeye_calibration.yaml");
    }
}

void TimeShiftCalibrator::reset() {
    samples_.clear();
    observation_ = {};
    latest_ = {};
}

void TimeShiftCalibrator::observe(cv::Mat& image, Time timestamp) {
    if (timestamp <= latest_) return;
    latest_ = timestamp;
    observation_ = {};
    while (!samples_.empty() && timestamp - samples_.front().stamp > 12s)
        samples_.pop_front();

    std::vector<cv::Point2f> pixels;
    std::vector<cv::Point3f> points;
    if (!detect_board(board_, image, pixels, points)) return;
    observation_.detected = true;
    if (sharpness_ > 0) {
        observation_.sharpness_threshold = sharpness_;
        observation_.sharpness = compute_sharpness(image, pixels);
        if (*observation_.sharpness < sharpness_) {
            observation_.rejection = fmt::format(
                "整板已识别，原图清晰度 {:.1f} 低于 {:.1f}。先均匀补光，静止时检查对焦，摆动时注意拖影",
                *observation_.sharpness, sharpness_);
            return;
        }
    }

    // 以整板点集的质心为原点，避免对称图案角点序号翻转导致方向跳变。
    cv::Point3f center{};
    for (const auto& p : points) center += p;
    center *= 1.0f / static_cast<float>(points.size());
    for (auto& p : points) p -= center;

    cv::Mat rotation, translation;
    if (!cv::solvePnP(points, pixels, intrinsics_, distortion_, rotation, translation,
                      false, cv::SOLVEPNP_IPPE) ||
        !cv::checkRange(translation) || translation.at<double>(2) <= 0) {
        observation_.rejection = "整板已识别，位姿解算失败。请核对板型和相机内参";
        return;
    }
    std::vector<cv::Point2f> projected;
    cv::projectPoints(points, rotation, translation, intrinsics_, distortion_, projected);
    const double rms = calculate_reprojection_error(pixels, projected);
    if (!std::isfinite(rms) || rms > 2.0) {
        observation_.rejection = fmt::format(
            "整板已识别，重投影误差 {:.2f} px 未通过检查（上限 2 px）。请核对板型和相机内参", rms);
        return;
    }

    const cv::Mat position = handeye_.rotation * translation * 0.001 + handeye_.translation_m;
    Eigen::Vector3d ray;
    cv::cv2eigen(position, ray);
    if (!ray.allFinite() || ray.norm() < 1e-6) {
        observation_.rejection = "整板已识别，变换后的板中心方向无效。请检查手眼外参";
        return;
    }
    samples_.push_back({timestamp, ray.normalized()});
    observation_.accepted = true;
    cv::drawChessboardCorners(image, board_.boardSize, pixels, true);
}

std::vector<TimeShiftCalibrator::Sample>
TimeShiftCalibrator::matched(const PoseTimeline& poses) const {
    std::vector<Sample> result;
    for (const auto& sample : samples_) {
        if (poses.covers(sample.stamp - SEARCH_LIMIT, sample.stamp + SEARCH_LIMIT))
            result.push_back(sample);
    }
    return result;
}

MotionProgress TimeShiftCalibrator::progress(const PoseTimeline& poses) const {
    MotionProgress p;
    p.board = observation_;
    p.imu_ready = poses.covers(latest_ - 120ms, latest_ - 60ms);
    const auto frames = matched(poses);
    p.frames = static_cast<int>(frames.size());
    if (frames.empty()) return p;

    p.duration_s = std::chrono::duration<double>(frames.back().stamp - frames.front().stamp).count();
    const auto& start = frames.front().direction;
    Swing horizontal(0), vertical(0);
    for (const auto& sample : frames) {
        const auto& d = sample.direction;
        horizontal.update(std::atan2(start.x() * d.y() - start.y() * d.x(),
                                     start.x() * d.x() + start.y() * d.y()) * TO_DEG);
        vertical.update((std::asin(std::clamp(d.z(), -1.0, 1.0)) -
                         std::asin(std::clamp(start.z(), -1.0, 1.0))) * TO_DEG);
    }
    const auto& axis = horizontal.high - horizontal.low >= vertical.high - vertical.low
                     ? horizontal : vertical;
    p.swing_deg = axis.high - axis.low;
    p.turns = axis.turns;
    return p;
}

TimeShiftResult TimeShiftCalibrator::evaluate(
    const PoseTimeline& poses, std::optional<double> fixed_ms
) const {
    const auto hint = progress(poses).hint();
    if (!hint.empty()) throw std::runtime_error(hint);
    const auto frames = matched(poses);
    // 每个偏移下固定板中心在世界系中的方向应保持不变，统计相对平均方向的角误差。
    const auto score = [&](double ms) {
        const auto shift = std::chrono::duration_cast<Time::duration>(
            std::chrono::duration<double, std::milli>(ms));
        std::vector<Eigen::Vector3d> rays;
        rays.reserve(frames.size());
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        for (const auto& sample : frames) {
            const auto pose = poses.sample(sample.stamp + shift);
            if (!pose) throw std::runtime_error("姿态缺样，请检查串口后重新采集");
            rays.push_back(*pose * sample.direction);
            sum += rays.back();
        }
        if (sum.norm() < 1e-6) throw std::runtime_error("方向数据异常，请检查手眼外参");
        const Eigen::Vector3d mean = sum.normalized();
        double squares = 0;
        for (const auto& ray : rays) {
            const double angle = std::atan2(mean.cross(ray).norm(), mean.dot(ray));
            squares += angle * angle;
        }
        return std::sqrt(squares / rays.size()) * TO_DEG;
    };

    TimeShiftResult result;
    result.zero_deg = score(0);
    result.current_deg = score(current_ms_);
    if (fixed_ms) {
        if (!std::isfinite(*fixed_ms) || std::abs(*fixed_ms) > SEARCH_LIMIT.count())
            throw std::runtime_error("待验证偏移超出 ±60 ms");
        result.shift_ms = *fixed_ms;
        result.compensated_deg = score(*fixed_ms);
        return result;
    }

    result.compensated_deg = result.zero_deg;
    for (int ms = -SEARCH_LIMIT.count(); ms <= SEARCH_LIMIT.count(); ++ms) {
        const double error = score(ms);
        if (error < result.compensated_deg) {
            result.shift_ms = ms;
            result.compensated_deg = error;
        }
    }
    if (std::abs(result.shift_ms) >= SEARCH_LIMIT.count())
        throw std::runtime_error("最优值落在搜索边界，请检查时间戳、曝光和姿态方向后重新采集");
    if (std::min(score(-SEARCH_LIMIT.count()), score(SEARCH_LIMIT.count())) -
            result.compensated_deg < 0.05)
        throw std::runtime_error("误差随偏移变化太小，请确认姿态在更新并增加往复速度");
    return result;
}
} // namespace qd::calibrate
