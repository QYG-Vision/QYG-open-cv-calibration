#include <gtest/gtest.h>

#include <chrono>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <pty.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

#include "serial_driver.hpp"
#include "config_manager.hpp"

namespace {

constexpr auto CHILD_EXIT_TIMEOUT = std::chrono::milliseconds(600);

// 32 字节回传帧：大端 float32，角度直接使用 rad。
std::array<uint8_t, 32> make_frame(float yaw_radians, float pitch_radians = 0.0F,
                                  float roll_radians = 0.0F) {
    std::array<uint8_t, 32> frame{};
    frame[0] = 0xFE;
    frame[31] = 0x0D;
    const auto put_float = [&frame](size_t offset, float value) {
        uint32_t bits;
        std::memcpy(&bits, &value, sizeof(bits));
        for (size_t i = 0; i < 4; ++i)
            frame[offset + i] = static_cast<uint8_t>(bits >> (24 - 8 * i));
    };
    put_float(2, roll_radians);
    put_float(6, pitch_radians);
    put_float(10, yaw_radians);
    put_float(14, 15.5F);
    return frame;
}

class SerialDriverShutdownTest : public ::testing::Test {
protected:
    void SetUp() override {
        ASSERT_EQ(openpty(&master_fd_, &slave_fd_, slave_name_, nullptr, nullptr), 0);
        config_path_ = std::filesystem::temp_directory_path() /
                       ("serial-driver-shutdown-" + std::to_string(getpid()) + ".yaml");
        std::ofstream config(config_path_);
        ASSERT_TRUE(config.is_open());
        config << "Serial:\n"
               << "  port_name: " << slave_name_ << "\n"
               << "  baud_rate: 921600\n";
    }

    void TearDown() override {
        if (master_fd_ >= 0) close(master_fd_);
        if (slave_fd_ >= 0) close(slave_fd_);
        std::filesystem::remove(config_path_);
    }

    int master_fd_ = -1;
    int slave_fd_ = -1;
    char slave_name_[128]{};
    std::filesystem::path config_path_;
};

TEST_F(SerialDriverShutdownTest, DestructionCompletesWithoutIncomingData) {
    const pid_t child = fork();
    ASSERT_GE(child, 0);

    if (child == 0) {
        {
            Serial_driver driver(config_path_.string());
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        _exit(EXIT_SUCCESS);
    }

    int status = 0;
    const auto deadline = std::chrono::steady_clock::now() + CHILD_EXIT_TIMEOUT;
    while (waitpid(child, &status, WNOHANG) == 0 &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (waitpid(child, &status, WNOHANG) == 0) {
        kill(child, SIGKILL);
        waitpid(child, &status, 0);
        FAIL() << "Serial_driver destruction blocked with no incoming serial data";
    }

    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), EXIT_SUCCESS);
}

TEST_F(SerialDriverShutdownTest, ReadReturnsPromptlyWithoutIncomingData) {
    const pid_t child = fork();
    ASSERT_GE(child, 0);

    if (child == 0) {
        Serial_driver driver(config_path_.string());
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        const auto begin = std::chrono::steady_clock::now();
        [[maybe_unused]] const auto pose = driver.read(std::chrono::steady_clock::now());
        const auto elapsed = std::chrono::steady_clock::now() - begin;
        _exit(elapsed < std::chrono::milliseconds(500) ? EXIT_SUCCESS : EXIT_FAILURE);
    }

    int status = 0;
    const auto deadline = std::chrono::steady_clock::now() + CHILD_EXIT_TIMEOUT;
    while (waitpid(child, &status, WNOHANG) == 0 &&
           std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (waitpid(child, &status, WNOHANG) == 0) {
        kill(child, SIGKILL);
        waitpid(child, &status, 0);
        FAIL() << "Serial_driver::read blocked with no incoming serial data";
    }

    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), EXIT_SUCCESS);
}

TEST_F(SerialDriverShutdownTest, ReadsFrameSplitAcrossMultipleSerialReads) {
    Serial_driver driver(config_path_.string());
    const auto frame = make_frame(static_cast<float>(M_PI / 6.0));

    ASSERT_EQ(write(master_fd_, frame.data(), 8), 8);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    ASSERT_EQ(write(master_fd_, frame.data() + 8, frame.size() - 8),
              static_cast<ssize_t>(frame.size() - 8));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    const Eigen::Quaterniond expected = driver.rpyToQuat(0.0, 0.0, M_PI / 6.0);
    const Eigen::Quaterniond actual = driver.read(std::chrono::steady_clock::now());
    EXPECT_GT(std::abs(actual.dot(expected)), 0.999);
}

TEST_F(SerialDriverShutdownTest, ConvertsQdPitchFeedbackToRosGimbalPitch) {
    Serial_driver driver(config_path_.string());
    // 电控 pitch = +10°（线路传 rad，向下为正），TF 直接使用同号弧度。
    const auto frame = make_frame(0.0F, static_cast<float>(M_PI / 18.0));
    ASSERT_EQ(write(master_fd_, frame.data(), frame.size()),
              static_cast<ssize_t>(frame.size()));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    const Eigen::Quaterniond actual = driver.read(std::chrono::steady_clock::now());
    EXPECT_NEAR(actual.w(), 0.9961946980917455, 1e-8);
    EXPECT_NEAR(actual.x(), 0.0, 1e-9);
    EXPECT_NEAR(actual.y(), 0.08715574274765817, 1e-8);
    EXPECT_NEAR(actual.z(), 0.0, 1e-9);
}

TEST_F(SerialDriverShutdownTest, InterpolatesBetweenBracketingSerialSamples) {
    Serial_driver driver(config_path_.string());
    const auto first = make_frame(0.0F);
    const auto second = make_frame(static_cast<float>(M_PI / 9.0));
    ASSERT_EQ(write(master_fd_, first.data(), first.size()), static_cast<ssize_t>(first.size()));
    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    const auto target_timestamp = std::chrono::steady_clock::now();
    std::thread writer([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        EXPECT_EQ(write(master_fd_, second.data(), second.size()),
                  static_cast<ssize_t>(second.size()));
    });
    const Eigen::Quaterniond actual = driver.read(target_timestamp);
    writer.join();

    const double yaw = std::atan2(
        2.0 * (actual.w() * actual.z() + actual.x() * actual.y()),
        1.0 - 2.0 * (actual.y() * actual.y() + actual.z() * actual.z()));
    EXPECT_GT(yaw, 0.05);
    EXPECT_LT(yaw, 0.30);
}

TEST_F(SerialDriverShutdownTest, UsesAllThreeRadiansWithoutPitchSignInversion) {
    Serial_driver driver(config_path_.string());
    const auto frame = make_frame(-1.25F, -0.25F, 0.5F);
    ASSERT_EQ(write(master_fd_, frame.data(), frame.size()), static_cast<ssize_t>(frame.size()));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    const Eigen::Quaterniond actual = driver.read(std::chrono::steady_clock::now());
    const Eigen::Quaterniond expected = Eigen::AngleAxisd(-1.25, Eigen::Vector3d::UnitZ())
        * Eigen::AngleAxisd(-0.25, Eigen::Vector3d::UnitY())
        * Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitX());
    EXPECT_GT(std::abs(actual.dot(expected)), 1.0 - 1e-12);
}

TEST_F(SerialDriverShutdownTest, InvalidAgeOnlyUpdatesDiagnostics) {
    Serial_driver driver(config_path_.string());
    auto frame = make_frame(1.0F);
    frame[30] = 0xFF;
    ASSERT_EQ(write(master_fd_, frame.data(), frame.size()), static_cast<ssize_t>(frame.size()));
    for (int i = 0; i < 50 && !driver.latest_feedback(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    const auto fb = driver.latest_feedback();
    ASSERT_TRUE(fb);
    EXPECT_FALSE(fb->pose_valid());
    EXPECT_TRUE(driver.pose_history().latest().isApprox(Eigen::Quaterniond::Identity()));
}

TEST_F(SerialDriverShutdownTest, SkipsInvalidFrameAndReadsFollowingValidFeedback) {
    Serial_driver driver(config_path_.string());
    auto bad = make_frame(1.0F);
    bad[1] = 6; // 与主工程一致，非法 mode 不得入姿态队列。
    const auto valid = make_frame(-0.5F, 0.25F);
    ASSERT_EQ(write(master_fd_, bad.data(), bad.size()), static_cast<ssize_t>(bad.size()));
    ASSERT_EQ(write(master_fd_, valid.data(), valid.size()), static_cast<ssize_t>(valid.size()));
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto actual = driver.read(std::chrono::steady_clock::now());
    const Eigen::Quaterniond expected = Eigen::AngleAxisd(-0.5, Eigen::Vector3d::UnitZ())
        * Eigen::AngleAxisd(0.25, Eigen::Vector3d::UnitY());
    EXPECT_GT(std::abs(actual.dot(expected)), 1.0 - 1e-12);
}

} // namespace

TEST(PoseTimeline, OnlineWrapDuplicateReorderAndRepeatedQueries) {
    using namespace std::chrono_literals;
    qd::PoseTimeline history(qd::McuTimestampUnit::Milliseconds);
    auto rx = qd::PoseTimeline::Time{} + 1s;
    auto a = Eigen::Quaterniond::Identity();
    Eigen::Quaterniond b(Eigen::AngleAxisd(1, Eigen::Vector3d::UnitZ()));
    history.push(rx - 20ms, 0xfffffff6u, a);
    history.push(rx, 10, b);
    history.push(rx, 10, a);
    history.push(rx, 9, a);
    for (double k : {0.25, 0.75, 0.5}) {
        auto q = history.sample(rx - 20ms + std::chrono::milliseconds(int(20*k)));
        ASSERT_TRUE(q);
        EXPECT_LT(q->angularDistance(a.slerp(k, b)), 1e-7);
    }
    EXPECT_FALSE(history.sample(rx + 1ms));
    EXPECT_FALSE(history.sample(rx - 21ms));
    history.push(rx + 150ms, 160, b);
    EXPECT_FALSE(history.sample(rx + 70ms));
    history.push(rx + 160ms, 0, a);
    EXPECT_TRUE(history.latest().isApprox(b));
    history.push(rx + 170ms, 1, a);
    history.push(rx + 180ms, 2, a);
    history.push(rx + 2s, 2, b);
    EXPECT_FALSE(history.sample(rx + 2s));
    EXPECT_TRUE(history.latest().isApprox(a));
    ASSERT_TRUE(history.sample(rx - 10ms));
    EXPECT_LT(history.sample(rx - 10ms)->angularDistance(a.slerp(0.5, b)), 1e-7);
}

TEST_F(SerialDriverShutdownTest, AppliesNegativeShiftToOnlineMcuSamples) {
    std::ofstream(config_path_, std::ios::app)
        << "  use_mcu_timestamp: true\n  timeshift_cam_imu: -0.04\n";
    Serial_driver driver(config_path_.string());
    auto first = make_frame(0);
    auto second = make_frame(1);
    second[21] = 80;
    ASSERT_EQ(write(master_fd_, first.data(), first.size()), 32);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    auto now = std::chrono::steady_clock::now();
    ASSERT_EQ(write(master_fd_, second.data(), second.size()), 32);
    auto q = driver.read_aligned(now);
    ASSERT_TRUE(q);
    EXPECT_NEAR(q->angularDistance(Eigen::Quaterniond::Identity()), 0.5, 0.2);
}


TEST_F(SerialDriverShutdownTest, WorkbenchPersistsSerialShiftAndMode) {
    qd::ConfigManager manager(config_path_.string());
    std::string error;
    ASSERT_TRUE(manager.update_from_json(
        R"({"Serial":{"use_mcu_timestamp":true,"timeshift_cam_imu":-8.121e-5}})", error));
    auto cfg = YAML::LoadFile(config_path_);
    EXPECT_TRUE(cfg["Serial"]["use_mcu_timestamp"].as<bool>());
    EXPECT_DOUBLE_EQ(cfg["Serial"]["timeshift_cam_imu"].as<double>(), -8.121e-5);
    EXPECT_FALSE(cfg["timeshift_cam_imu"]);
    EXPECT_NE(manager.to_json().find("\"use_mcu_timestamp\": true"), std::string::npos);
}

TEST_F(SerialDriverShutdownTest, SavesBothUnitsWithoutRescalingTheOffset) {
    qd::ConfigManager manager(config_path_.string());
    std::string error;
    EXPECT_NE(manager.to_json().find("\"mcu_timestamp_unit\": \"ms\""), std::string::npos);
    for (const std::string unit: { "us", "ms", "us" }) {
        ASSERT_TRUE(manager.update_from_json(
            "{\"Serial\":{\"use_mcu_timestamp\":true,\"mcu_timestamp_unit\":\"" + unit
                + "\",\"timeshift_cam_imu\":-0.003}}",
            error
        )) << error;
        ASSERT_TRUE(manager.update_from_json(R"({"Serial":{"baud_rate":921600}})", error));
        const auto serial = YAML::LoadFile(config_path_)["Serial"];
        EXPECT_EQ(serial["mcu_timestamp_unit"].as<std::string>(), unit);
        EXPECT_DOUBLE_EQ(serial["timeshift_cam_imu"].as<double>(), -0.003);
        EXPECT_NE(
            manager.to_json().find("\"mcu_timestamp_unit\": \"" + unit + "\""),
            std::string::npos
        );
        Serial_driver driver(config_path_.string());
        EXPECT_EQ(driver.timestamp_unit(), qd::parse_mcu_timestamp_unit(unit));
    }
    const auto before = manager.to_json();
    for (const std::string value: { "\"ns\"", "\"\"", "null", "42", "true", "[]", "{}" }) {
        EXPECT_FALSE(
            manager.update_from_json("{\"Serial\":{\"mcu_timestamp_unit\":" + value + "}}", error)
        );
        EXPECT_EQ(manager.to_json(), before);
    }
}

TEST_F(SerialDriverShutdownTest, RejectsUnknownUnitBeforeOpeningSerial) {
    std::ofstream(config_path_, std::ios::app)
        << "  use_mcu_timestamp: true\n  mcu_timestamp_unit: ns\n";
    EXPECT_THROW(Serial_driver { config_path_.string() }, std::invalid_argument);
}

TEST_F(SerialDriverShutdownTest, ReceivesMicrosecondBatchAcrossZero) {
    using namespace std::chrono_literals;
    std::ofstream(config_path_, std::ios::app)
        << "  use_mcu_timestamp: true\n  mcu_timestamp_unit: us\n";
    Serial_driver driver(config_path_.string());
    using Frame = qd::qdproto::QdReceiveFrame;
    constexpr auto OFFSET = offsetof(Frame, mcu_timestamp_raw);
    std::array<uint8_t, 3 * sizeof(Frame)> batch {};
    const std::array<uint32_t, 3> ticks { 0xfffffe0cU, 0U, 500U };
    for (size_t i = 0; i < ticks.size(); ++i) {
        auto frame = make_frame(0.5F * i);
        for (unsigned j = 0; j < 4; ++j)
            frame[OFFSET + j] = static_cast<uint8_t>(ticks[i] >> (24 - j * 8));
        std::copy(frame.begin(), frame.end(), batch.begin() + i * frame.size());
    }
    ASSERT_EQ(write(master_fd_, batch.data(), batch.size()), static_cast<ssize_t>(batch.size()));
    for (int i = 0; i < 100 && driver.pose_history().samples().size() < 3; ++i)
        std::this_thread::sleep_for(2ms);
    const auto history = driver.pose_history();
    const auto& poses = history.samples();
    ASSERT_EQ(poses.size(), 3u);
    EXPECT_EQ(poses[1].tick, 0u);
    EXPECT_EQ(poses[1].t - poses[0].t, 500us);
    EXPECT_EQ(poses[2].t - poses[1].t, 500us);
    auto pose = driver.read_aligned(poses[1].t - 250us);
    ASSERT_TRUE(pose);
    EXPECT_NEAR(pose->angularDistance(Eigen::Quaterniond::Identity()), 0.25, 1e-8);
}

TEST(PoseTimeline, RestoresSubmillisecondSpacingWithoutChangingAcceptedTimes) {
    using namespace std::chrono_literals;
    qd::PoseTimeline history(qd::McuTimestampUnit::Microseconds);
    const auto rx = qd::PoseTimeline::Time {} + 1s;
    const auto wall = std::chrono::system_clock::time_point {} + 1'800'000'000s + 123456789ns;
    const auto a = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond b(Eigen::AngleAxisd(1, Eigen::Vector3d::UnitZ()));
    history.push_batch(
        rx,
        wall,
        { { 0xffffff06U, a }, { 0U, b }, { 0U, a }, { 0xffffffffU, a }, { 0xfff00000U, a } }
    );
    ASSERT_EQ(history.samples().size(), 2u);
    EXPECT_EQ(history.samples().front().t, rx - 250us);
    EXPECT_EQ(history.samples().back().t, rx);
    EXPECT_TRUE(history.covers(rx - 250us, rx));
    auto q = history.sample(rx - 125us);
    ASSERT_TRUE(q);
    EXPECT_LT(q->angularDistance(a.slerp(0.5, b)), 1e-9);
    history.push_batch(rx + 5ms, wall + 5ms, { { 250, a }, { 500, b } });
    ASSERT_EQ(history.samples().size(), 4u);
    EXPECT_EQ(history.samples()[0].t, rx - 250us);
    EXPECT_EQ(history.samples()[1].t, rx);
    EXPECT_EQ(history.samples()[3].t, rx + 500us);
    EXPECT_FALSE(history.sample(rx + 501us));
}

TEST(PoseTimeline, SamePhysicalIntervalsUseIdenticalTimingAndGapLimits) {
    using namespace std::chrono_literals;
    const auto rx = qd::PoseTimeline::Time {} + 1s;
    const auto wall = std::chrono::system_clock::time_point {} + 1'800'000'000s + 123456789ns;
    const auto q = Eigen::Quaterniond::Identity();
    for (auto unit: { qd::McuTimestampUnit::Microseconds, qd::McuTimestampUnit::Milliseconds }) {
        qd::PoseTimeline history(unit);
        const uint32_t scale = unit == qd::McuTimestampUnit::Microseconds ? 1000U : 1U;
        history.push_batch(rx, wall, { { 0U - 20U * scale, q }, { 0U, q } });
        history.push_batch(rx + 21ms, wall + 21ms, { { 21 * scale, q } });
        history.push_batch(rx + 122ms, wall + 122ms, { { 122 * scale, q } });
        ASSERT_EQ(history.samples().size(), 4u);
        EXPECT_EQ(history.samples().front().t, rx - 20ms);
        EXPECT_EQ(history.samples().back().t, rx + 122ms);
        EXPECT_TRUE(history.covers(rx - 20ms, rx));
        EXPECT_FALSE(history.covers(rx, rx + 21ms));
        EXPECT_TRUE(history.sample(rx + 10ms));
        EXPECT_FALSE(history.sample(rx + 70ms));
    }
}

TEST(PoseTimeline, HostClockStepsStartNewSegmentsWithoutLosingOneSecond) {
    using namespace std::chrono_literals;
    const auto rx = qd::PoseTimeline::Time {} + 1s;
    const auto wall = qd::PoseTimeline::WallTime {} + 10s;
    const auto q = Eigen::Quaterniond::Identity();
    qd::PoseTimeline history;
    history.push_batch(rx, wall, { { 0, q } });
    history.push_batch(rx + 5ms, wall + 5ms - 1s, { { 5000, q } });
    history.push_batch(rx + 10ms, wall + 10ms - 1s, { { 10000, q } });
    history.push_batch(rx + 15ms, wall + 15ms, { { 15000, q } });
    ASSERT_EQ(history.samples().size(), 4u);
    EXPECT_FALSE(history.sample(rx + 2ms));
    EXPECT_TRUE(history.covers(rx + 5ms, rx + 10ms));
    EXPECT_FALSE(history.covers(rx + 10ms, rx + 15ms));
    EXPECT_EQ(history.samples().back().t, rx + 15ms);
}

TEST(PoseTimeline, RejectsFrozenTicksUntilProgressInBothUnits) {
    using namespace std::chrono_literals;
    const auto start = qd::PoseTimeline::Time {} + 1s;
    const auto q = Eigen::Quaterniond::Identity();
    for (auto unit: { qd::McuTimestampUnit::Microseconds, qd::McuTimestampUnit::Milliseconds }) {
        qd::PoseTimeline history(unit);
        history.push(start, 42, q);
        history.push(start + 210ms, 42, q);
        history.push(start + 211ms, 42, q);
        ASSERT_EQ(history.samples().size(), 1u);
        EXPECT_EQ(history.samples().front().t, start);
        EXPECT_FALSE(history.sample(start + 211ms));
        history.push(start + 220ms, 43, q);
        ASSERT_EQ(history.samples().size(), 2u);
        EXPECT_EQ(history.samples().back().t, start + 220ms);
        EXPECT_TRUE(history.samples().back().starts_segment);
        EXPECT_FALSE(history.covers(start, start + 220ms));
    }
}

TEST(PoseTimeline, KeepsFifteenSecondsAtTwoKilohertz) {
    using namespace std::chrono_literals;
    qd::PoseTimeline history;
    const auto start = qd::PoseTimeline::Time {} + 1s;
    const auto q = Eigen::Quaterniond::Identity();
    for (uint32_t tick = 0; tick <= 16'000'000; tick += 500)
        history.push(start + std::chrono::microseconds(tick), tick, q);
    ASSERT_FALSE(history.samples().empty());
    EXPECT_EQ(history.samples().front().t, start + 1s);
    EXPECT_TRUE(history.covers(start + 2s, start + 16s));
    EXPECT_LE(history.samples().size(), 30001u);
}

TEST(PoseTimeline, RestartsDoNotInterpolateAcrossClockSegments) {
    using namespace std::chrono_literals;
    const auto rx = qd::PoseTimeline::Time {} + 1s;
    const auto q = Eigen::Quaterniond::Identity();
    qd::PoseTimeline history;
    history.push(rx, 30'000'000, q);
    history.push(rx + 1ms, 0, q);
    history.push(rx + 2ms, 1000, q);
    history.push(rx + 3ms, 2000, q);
    EXPECT_FALSE(history.sample(rx + 2ms));
    EXPECT_FALSE(history.covers(rx, rx + 3ms));
    history.push(rx + 4ms, 3000, q);
    EXPECT_TRUE(history.covers(rx + 3ms, rx + 4ms));
    history.push(rx + 300ms, 4000, q);
    EXPECT_TRUE(history.samples().empty());
}

TEST(PoseTimeline, BatchedSamplesCannotRewriteEarlierPoseTimes) {
    using namespace std::chrono_literals;
    qd::PoseTimeline history(qd::McuTimestampUnit::Milliseconds);
    const auto start = qd::PoseTimeline::Time{} + 1s;
    const auto a = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond b(Eigen::AngleAxisd(1, Eigen::Vector3d::UnitZ()));
    history.push(start, 0, a);
    history.push(start, 10, b);
    ASSERT_EQ(history.samples().size(), 1u);
    EXPECT_TRUE(history.latest().isApprox(a));
    history.push(start + 10ms, 20, b);
    EXPECT_EQ(history.samples().front().t, start);
    EXPECT_FALSE(history.sample(start - 1ms));
}

TEST(McuRateMonitor, UsesBatchTailsAndRawTicksAcrossWrapInBothUnits) {
    using namespace std::chrono_literals;
    using Unit = qd::McuTimestampUnit;
    const auto start = qd::PoseTimeline::Time{} + 1s;
    const auto q = Eigen::Quaterniond::Identity();
    for (const auto unit : {Unit::Microseconds, Unit::Milliseconds}) {
        const uint32_t scale = unit == Unit::Microseconds ? 1000 : 1;
        const auto wrong = unit == Unit::Microseconds ? Unit::Milliseconds : Unit::Microseconds;
        qd::McuRateMonitor monitor, host;
        for (uint32_t i = 0; i <= 10; ++i) {
            const auto now = start + i * 50ms;
            const uint32_t tick = (50 * i - 250) * scale;
            const std::vector<qd::PoseTimeline::McuPose> batch {
                {tick - 25 * scale, q}, {tick, q}, {tick, q}, {tick - scale, q}
            };
            EXPECT_EQ(monitor.observe(now, batch, wrong), i == 10);
            EXPECT_FALSE(host.observe(now, batch, std::nullopt));
            EXPECT_FALSE(host.mismatch());
            const auto stats = monitor.reading(now);
            EXPECT_EQ(stats.duplicates, i + 1);
            EXPECT_EQ(stats.out_of_order, i + 1);
            if (i < 5) {
                EXPECT_FALSE(stats.detected);
            } else {
                EXPECT_EQ(stats.detected, unit);
                EXPECT_DOUBLE_EQ(stats.pose_hz, 40.0);
                EXPECT_DOUBLE_EQ(stats.ticks_per_second, 1000.0 * scale);
            }
        }
        EXPECT_TRUE(monitor.mismatch());
        EXPECT_FALSE(monitor.observe(start + 1200ms, {{0, q}}, wrong));
        EXPECT_TRUE(monitor.mismatch());
        EXPECT_FALSE(monitor.reading(start + 1200ms).detected);
    }
}

TEST(McuRateMonitor, FreezesAndRestartsCannotReuseAnOldWindow) {
    using namespace std::chrono_literals;
    using Unit = qd::McuTimestampUnit;
    const auto start = qd::PoseTimeline::Time{} + 1s;
    const auto q = Eigen::Quaterniond::Identity();
    qd::McuRateMonitor monitor;
    for (uint32_t i = 0; i <= 10; ++i)
        monitor.observe(start + i * 25ms, {{1000U + i * 25U, q}}, Unit::Milliseconds);
    EXPECT_EQ(monitor.reading(start + 250ms).detected, Unit::Milliseconds);
    monitor.observe(start + 800ms, {{1250U, q}}, Unit::Milliseconds);
    const auto stale = monitor.reading(start + 800ms);
    EXPECT_TRUE(stale.stale);
    EXPECT_FALSE(stale.detected);
    EXPECT_EQ(stale.duplicates, 1u);
    EXPECT_FALSE(monitor.observe(start + 810ms, {{0, q}, {1, q}, {2, q}}, Unit::Milliseconds));
    EXPECT_FALSE(monitor.reading(start + 810ms).detected);
    for (uint32_t i = 1; i <= 10; ++i)
        monitor.observe(start + 810ms + i * 25ms, {{2 + i * 25U, q}}, Unit::Milliseconds);
    const auto fresh = monitor.reading(start + 1060ms);
    EXPECT_FALSE(fresh.stale);
    EXPECT_FALSE(fresh.mismatch);
    EXPECT_EQ(fresh.detected, Unit::Milliseconds);
    EXPECT_EQ(fresh.out_of_order, 3u);
}
