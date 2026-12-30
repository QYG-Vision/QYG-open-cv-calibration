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

    static PoseTimeline capture(TimeShiftCalibrator& cal, int shift_ms, double hz,
                                int frame_period_ms = 100, int pose_period_ms = 5) {
        PoseTimeline poses;
        const auto start = PoseTimeline::Time{} + 10s;
        for (int t = 0; t <= 5000; t += pose_period_ms) {
            const auto stamp = start + std::chrono::milliseconds(t);
            const double angle = 0.09 * std::sin(2 * CV_PI * hz * t / 1000);
            poses.push(stamp, 1000000 + t * 1000, Eigen::Quaterniond(
                Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ())));
            if (t >= 100 && t <= 4900 && t % frame_period_ms == 0) {
                auto image = board(angle);
                cal.observe(image, stamp - std::chrono::milliseconds(shift_ms));
            }
        }
        return poses;
    }

    std::filesystem::path previous, scratch;
};

TEST_F(DynamicTiming, DistinguishesMissingDimAndAcceptedBoardsWithoutReusingScores) {
    std::ofstream("config.yaml", std::ios::app) << "auto_collect_sharpness_threshold: 40\n";
    TimeShiftCalibrator cal("config.yaml");
    PoseTimeline poses;
    const auto stamp = PoseTimeline::Time{} + 10s;
    for (auto t = stamp - 200ms; t <= stamp + 200ms; t += 5ms)
        poses.push(t, std::nullopt, Eigen::Quaterniond::Identity());

    auto dim = board(0);
    cv::GaussianBlur(dim, dim, cv::Size(), 2.5);
    dim.convertTo(dim, -1, 0.45);
    cal.observe(dim, stamp);
    const auto soft = cal.progress(poses);
    ASSERT_TRUE(soft.imu_ready);
    ASSERT_TRUE(soft.board.detected);
    ASSERT_TRUE(soft.board.sharpness);
    EXPECT_LT(*soft.board.sharpness, soft.board.sharpness_threshold);
    EXPECT_FALSE(soft.board.accepted);
    EXPECT_EQ(soft.frames, 0);
    EXPECT_NE(soft.hint().find("清晰度"), std::string::npos);

    cv::Mat blank = cv::Mat::zeros(dim.size(), dim.type());
    cal.observe(blank, stamp + 10ms);
    const auto missing = cal.progress(poses);
    EXPECT_FALSE(missing.board.detected);
    EXPECT_FALSE(missing.board.sharpness);
    EXPECT_NE(missing.hint().find("未检测到整板"), std::string::npos);

    auto clear = board(0);
    cal.observe(clear, stamp + 20ms);
    const auto good = cal.progress(poses);
    EXPECT_TRUE(good.board.detected);
    EXPECT_TRUE(good.board.accepted);
    EXPECT_TRUE(good.board.rejection.empty());
    EXPECT_EQ(good.frames, 1);
    EXPECT_NE(good.hint().find("摆幅"), std::string::npos);
    cal.reset();
    EXPECT_FALSE(cal.progress(poses).board.sharpness);
}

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

TEST_F(DynamicTiming, EightFpsWithContinuousPosesCanRecoverAKnownOffset) {
    TimeShiftCalibrator cal("config.yaml");
    // 每 125 ms 一帧，每 1 ms 一份姿态。偏移仅用于生成测试数据。
    const auto poses = capture(cal, 10, 0.85, 125, 1);
    const auto p = cal.progress(poses);
    ASSERT_TRUE(p.hint().empty()) << p.hint();
    EXPECT_EQ(p.frames, 39);
    EXPECT_NEAR(p.duration_s, 4.75, 1e-6);
    EXPECT_NEAR(cal.evaluate(poses, std::nullopt).shift_ms, 10, 1);
}
} // namespace
