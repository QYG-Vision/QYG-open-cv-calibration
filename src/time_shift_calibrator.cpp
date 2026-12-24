#include "time_shift_calibrator.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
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
    if (!imu_ready) return "等待连续姿态。检查串口、采样时间戳和反馈频率";
    if (!board_visible) return "让整块板回到画面内。若有拖影，请缩短曝光并补光";
    if (swing_deg < 6) return "左右摆动云台，让总摆幅达到 6°，保持整块板可见";
    if (turns < 3) return "继续往复，平滑加减速并至少换向 3 次";
    if (frames < 30 || duration_s < 4) return "继续往复，采满 4 秒且至少 30 帧";
    return {};
}

std::string TimeShiftResult::warning() const {
    if (std::abs(best_ms) >= SEARCH_LIMIT.count()) return "最优点触及搜索边界，请重新采集";
    if (max_interval_error_ms > 2)
        return "映射间隔与 MCU 间隔相差超过 2 ms，请检查 IMU CSV";
    if (std::abs(best_ms - shift_ms) > 2) return "独立复测与候选相差超过 2 ms，请检查时间抖动";
    if (near_high_ms - near_low_ms > 4) return "误差曲线过平，当前数据无法分辨偏移";
    if (left_ms && right_ms && std::abs(*left_ms - *right_ms) > 4)
        return "左右摆动估计相差超过 4 ms，请核对外参、拖影及姿态延迟";
    if (!left_ms || !right_ms) return "横向有效样本不足，无法判断左右一致性";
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
    board_visible_ = false;
    latest_ = {};
}

void TimeShiftCalibrator::observe(cv::Mat& image, Time timestamp) {
    if (timestamp <= latest_) return;
    latest_ = timestamp;
    board_visible_ = false;
    while (!samples_.empty() && timestamp - samples_.front().stamp > 12s)
        samples_.pop_front();

    std::vector<cv::Point2f> pixels;
    std::vector<cv::Point3f> points;
    if (!detect_board(board_, image, pixels, points)) return;
    if (sharpness_ > 0 && compute_sharpness(image, pixels) < sharpness_) return;

    // 以整板点集的质心为原点，避免对称图案角点序号翻转导致方向跳变。
    cv::Point3f center{};
    for (const auto& p : points) center += p;
    center *= 1.0f / static_cast<float>(points.size());
    for (auto& p : points) p -= center;

    cv::Mat rotation, translation;
    if (!cv::solvePnP(points, pixels, intrinsics_, distortion_, rotation, translation,
                      false, cv::SOLVEPNP_IPPE) ||
        !cv::checkRange(translation) || translation.at<double>(2) <= 0)
        return;
    std::vector<cv::Point2f> projected;
    cv::projectPoints(points, rotation, translation, intrinsics_, distortion_, projected);
    const double rms = calculate_reprojection_error(pixels, projected);
    if (!std::isfinite(rms) || rms > 2.0) return;

    const cv::Mat position = handeye_.rotation * translation * 0.001 + handeye_.translation_m;
    Eigen::Vector3d ray;
    cv::cv2eigen(position, ray);
    if (!ray.allFinite() || ray.norm() < 1e-6) return;
    samples_.push_back({timestamp, ray.normalized()});
    board_visible_ = true;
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
    p.board_visible = board_visible_;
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

void TimeShiftCalibrator::save_trace(const std::string& prefix, const PoseTimeline& poses,
                                      double shift_ms) const {
    using namespace std::chrono;
    const auto ns = [](Time t) { return duration_cast<nanoseconds>(t.time_since_epoch()).count(); };
    const auto yaw = [](const Eigen::Vector3d& v) { return std::atan2(v.y(), v.x()); };
    std::ofstream imu(prefix + "_imu.csv"), frames(prefix + "_frames.csv");
    imu << std::setprecision(17) << "mcu_ms,rx_steady_ns,mapped_steady_ns,rx_minus_mapped_ms,yaw_rad\n";
    for (const auto& p : poses.samples()) {
        if (p.tick) imu << *p.tick;
        imu << ',' << ns(p.rx) << ',' << ns(p.t) << ',' << duration<double, std::milli>(p.rx-p.t).count()
            << ',' << yaw(p.q * Eigen::Vector3d::UnitX()) << '\n';
    }
    frames << std::setprecision(17)
           << "image_steady_ns,gimbal_ray_rad,imu_zero_rad,imu_shift_rad,world_zero_rad,world_shift_rad\n";
    const auto shift = duration_cast<Time::duration>(duration<double, std::milli>(shift_ms));
    for (const auto& frame : matched(poses)) {
        const auto raw = poses.sample(frame.stamp);
        const auto fixed = poses.sample(frame.stamp + shift);
        if (!raw || !fixed) continue;
        frames << ns(frame.stamp) << ',' << yaw(frame.direction) << ','
               << yaw(*raw * Eigen::Vector3d::UnitX()) << ',' << yaw(*fixed * Eigen::Vector3d::UnitX())
               << ',' << yaw(*raw * frame.direction) << ',' << yaw(*fixed * frame.direction) << '\n';
    }
    imu.close();
    frames.close();
    if (!imu || !frames) throw std::runtime_error("写入时间诊断 CSV 失败");
}

TimeShiftResult TimeShiftCalibrator::evaluate(
    const PoseTimeline& poses, std::optional<double> fixed_ms
) const {
    const auto hint = progress(poses).hint();
    if (!hint.empty()) throw std::runtime_error(hint);
    const auto frames = matched(poses);
    TimeShiftResult result;
    const auto& history = poses.samples();
    for (size_t i = 1; i < history.size(); ++i) {
        const auto& a = history[i-1];
        const auto& b = history[i];
        if (!a.tick || !b.tick || b.t < frames.front().stamp - SEARCH_LIMIT ||
            a.t > frames.back().stamp + SEARCH_LIMIT) continue;
        const uint32_t ticks = *b.tick - *a.tick;
        const double interval = std::chrono::duration<double, std::milli>(b.t - a.t).count();
        result.max_interval_error_ms =
            std::max(result.max_interval_error_ms, std::abs(interval - ticks));
    }
    // 固定分组，避免搜索过程中改变样本集合。只用未补偿姿态判断云台转向。
    std::vector<int> signs;
    for (const auto& sample : frames) {
        const auto before = poses.sample(sample.stamp - 10ms);
        const auto after = poses.sample(sample.stamp + 10ms);
        if (!before || !after) throw std::runtime_error("姿态缺样，请重新采集");
        const Eigen::Vector3d a = *before * Eigen::Vector3d::UnitX();
        const Eigen::Vector3d b = *after * Eigen::Vector3d::UnitX();
        const double speed = std::atan2(a.x()*b.y() - a.y()*b.x(),
                                        a.x()*b.x() + a.y()*b.y()) * TO_DEG / 0.020;
        result.peak_yaw_deg_s = std::max(result.peak_yaw_deg_s, std::abs(speed));
        signs.push_back(speed > 5 ? 1 : (speed < -5 ? -1 : 0));
        if (signs.back() > 0) ++result.left_frames;
        if (signs.back() < 0) ++result.right_frames;
    }
    std::vector<double> left, right;
    // 方向分组共享全体样本的世界系平均方向，避免各自消去固定方向差。
    const auto score = [&](double ms, bool collect = false) {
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
        double left_sum = 0, right_sum = 0;
        size_t index = 0;
        for (const auto& ray : rays) {
            const double angle = std::atan2(mean.cross(ray).norm(), mean.dot(ray));
            squares += angle * angle;
            if (signs[index] > 0) left_sum += angle * angle;
            if (signs[index] < 0) right_sum += angle * angle;
            ++index;
        }
        if (collect) {
            left.push_back(left_sum);
            right.push_back(right_sum);
        }
        return std::sqrt(squares / rays.size()) * TO_DEG;
    };

    const int limit = static_cast<int>(SEARCH_LIMIT.count());
    for (int ms = -limit; ms <= limit; ++ms)
        result.curve_deg.push_back(score(ms, true));
    const auto best = [limit](const std::vector<double>& curve) {
        return static_cast<int>(std::min_element(curve.begin(), curve.end()) - curve.begin()) - limit;
    };
    const auto& curve = result.curve_deg;
    result.zero_deg = curve[limit];
    result.current_deg = score(current_ms_);
    result.best_ms = best(curve);
    const double minimum = curve[result.best_ms + limit];
    if (minimum == result.zero_deg) result.best_ms = 0;
    if (!fixed_ms && std::abs(result.best_ms) == limit)
        throw std::runtime_error("最优值落在搜索边界，请检查时间戳、曝光和姿态方向后重新采集");
    if (!fixed_ms && std::min(curve.front(), curve.back()) - minimum < 0.05)
        throw std::runtime_error("误差随偏移变化太小，请确认姿态在更新并增加往复速度");
    if (result.left_frames >= 8) result.left_ms = best(left);
    if (result.right_frames >= 8) result.right_ms = best(right);
    result.near_low_ms = result.near_high_ms = result.best_ms;
    for (int ms = -limit; ms <= limit; ++ms) {
        if (curve[ms + limit] <= minimum * 1.01) {
            result.near_low_ms = std::min(result.near_low_ms, ms);
            result.near_high_ms = std::max(result.near_high_ms, ms);
        }
    }
    result.shift_ms = fixed_ms.value_or(result.best_ms);
    if (!std::isfinite(result.shift_ms) || std::abs(result.shift_ms) > limit)
        throw std::runtime_error("待验证偏移超出 ±60 ms");
    result.compensated_deg = score(result.shift_ms);
    // 单独统计偏航角峰值，避免少量换向异常被全段均方根误差掩盖。
    const auto delta = std::chrono::duration_cast<Time::duration>(
        std::chrono::duration<double, std::milli>(result.shift_ms));
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3d> directions;
    for (const auto& sample : frames) {
        const auto q = poses.sample(sample.stamp + delta);
        if (!q) throw std::runtime_error("姿态覆盖不足");
        directions.push_back(*q * sample.direction);
        sum += directions.back();
    }
    for (const auto& d : directions) {
        const double angle = std::atan2(sum.x()*d.y() - sum.y()*d.x(),
                                        sum.x()*d.x() + sum.y()*d.y());
        result.max_yaw_error_deg = std::max(result.max_yaw_error_deg, std::abs(angle)*TO_DEG);
    }
    result.minus_one_deg = score(std::max(-60.0, result.shift_ms - 1));
    result.plus_one_deg = score(std::min(60.0, result.shift_ms + 1));
    return result;
}
} // namespace qd::calibrate
