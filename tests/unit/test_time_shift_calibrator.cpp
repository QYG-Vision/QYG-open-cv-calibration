#include "time_shift_calibrator.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <unistd.h>

namespace {
using namespace std::chrono_literals;
using qd::calibrate::TimeShiftCalibrator;
using qd::PoseTimeline;

class DynamicTiming : public testing::Test {
protected:
    void SetUp() override {
        cv::setNumThreads(1);
        previous = std::filesystem::current_path();
        scratch = std::filesystem::temp_directory_path() /
            ("qd-timing-" + std::to_string(getpid()));
        std::filesystem::create_directories(scratch);
        std::filesystem::current_path(scratch);
        std::ofstream("config.yaml") << R"(device: HIK
pattern: circles
pattern_rows: 7
pattern_cols: 7
square_size: 25
camera_matrix: [800, 0, 210, 0, 800, 110, 0, 0, 1]
distort_coeffs: [0, 0, 0, 0, 0]
Serial: {use_mcu_timestamp: true, timeshift_cam_imu: 0.0}
)";
        std::ofstream("handeye_calibration.yaml")
            << "R_camera2gimbal: [0, 0, 1, -1, 0, 0, 0, -1, 0]\n"
            << "t_camera2gimbal: [0, 0, 0]\n";
    }

    void TearDown() override {
        std::filesystem::current_path(previous);
        std::filesystem::remove_all(scratch);
    }

    // 固定标定板在转轴前方 900 mm。逐点投影到摆动相机，经过真实检测和 PnP。
    static cv::Mat board(double angle) {
        cv::Mat frame(220, 420, CV_8UC3, cv::Scalar::all(255));
        for (int y = -75; y <= 75; y += 25) {
            for (int x = -75; x <= 75; x += 25) {
                double z = 900 * std::cos(angle) - x * std::sin(angle);
                double u = 210 + 800 * (900 * std::sin(angle) + x * std::cos(angle)) / z;
                double v = 110 + 800 * y / z;
                cv::circle(frame, {cvRound(u * 256), cvRound(v * 256)}, 6 * 256,
                           cv::Scalar::all(0), cv::FILLED, cv::LINE_AA, 8);
            }
        }
        return frame;
    }

    static PoseTimeline capture(TimeShiftCalibrator& cal, int shift_ms, double hz) {
        PoseTimeline poses;
        const auto start = PoseTimeline::Time{} + 10s;
        for (int t = 0; t <= 5000; t += 5) {
            const auto stamp = start + std::chrono::milliseconds(t);
            const double angle = 0.09 * std::sin(2 * CV_PI * hz * t / 1000);
            poses.push(stamp, 1000000 + t * 1000, Eigen::Quaterniond(
                Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ())));
            if (t >= 100 && t <= 4900 && t % 100 == 0) {
                auto image = board(angle);
                cal.observe(image, stamp - std::chrono::milliseconds(shift_ms));
            }
        }
        return poses;
    }

    std::filesystem::path previous, scratch;
};

TEST_F(DynamicTiming, RecoversSignedOffsetsAndValidatesOnFreshMotion) {
    TimeShiftCalibrator cal("config.yaml");
    for (int shift : {-10, 0, 10}) {
        SCOPED_TRACE(shift);
        cal.reset();
        auto poses = capture(cal, shift, 0.85);
        ASSERT_TRUE(cal.progress(poses).hint().empty()) << cal.progress(poses).hint();
        const auto estimate = cal.evaluate(poses, std::nullopt);
        EXPECT_EQ(estimate.shift_ms, shift);
        cal.reset();
        EXPECT_THROW(cal.evaluate(poses, estimate.shift_ms), std::runtime_error);
        auto fresh = capture(cal, shift, 1.15);
        const auto verified = cal.evaluate(fresh, estimate.shift_ms);
        EXPECT_EQ(verified.improved(), shift != 0);
        if (shift != 0) EXPECT_FALSE(cal.evaluate(fresh, -shift).improved());
    }
}

TEST_F(DynamicTiming, RefusesMissingImuAndOutOfRangeShift) {
    TimeShiftCalibrator cal("config.yaml");
    auto poses = capture(cal, 10, 0.9);
    EXPECT_THROW(cal.evaluate(PoseTimeline{}, std::nullopt), std::runtime_error);
    EXPECT_THROW(cal.evaluate(poses, 61.0), std::runtime_error);
}
} // namespace
