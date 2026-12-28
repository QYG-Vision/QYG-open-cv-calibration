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

// 24 字节回传帧：大端 float32，角度直接使用 rad。
std::array<uint8_t, 24> make_frame(float yaw_radians, float pitch_radians = 0.0F,
                                  float roll_radians = 0.0F) {
    std::array<uint8_t, 24> frame{};
    frame[0] = 0xA5;
    frame[23] = 0x5A;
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

TEST(PoseTimeline, WrapDuplicateReorderAndRepeatedQueries) {
    using namespace std::chrono_literals;
    qd::PoseTimeline history(qd::PoseTimeline::Unit::Milliseconds);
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
        EXPECT_LT(q->angularDistance(a.slerp(k, b)), 1e-9);
    }
    EXPECT_FALSE(history.sample(rx + 1ms));
    EXPECT_FALSE(history.sample(rx - 21ms));
    history.push(rx + 150ms, 160, b);
    EXPECT_FALSE(history.sample(rx + 70ms));
    history.push(rx + 160ms, 0, a);
    EXPECT_FALSE(history.sample(rx + 160ms));
    history.push(rx + 165ms, 1, a);
    history.push(rx + 170ms, 2, a);
    history.push(rx + 175ms, 3, a);
    EXPECT_FALSE(history.sample(rx));
    EXPECT_TRUE(history.sample(rx + 175ms));
}

class BatchedMcuTest : public SerialDriverShutdownTest,
                       public testing::WithParamInterface<std::string> {};

TEST_P(BatchedMcuTest, AppliesNegativeShiftToBatchedMcuSamples) {
    std::ofstream(config_path_, std::ios::app)
        << "  use_mcu_timestamp: true\n  timeshift_cam_imu: -0.04\n"
        << "  mcu_timestamp_unit: " << GetParam() << "\n";
    Serial_driver driver(config_path_.string());
    auto first = make_frame(0);
    auto second = make_frame(1);
    // 两帧跨过 uint32 回绕，物理间隔均为 80 ms，中点姿态应相同。
    const uint32_t half = GetParam() == "us" ? 40000u : 40u;
    for (unsigned i = 0; i < 4; ++i) {
        first[18 + i] = static_cast<uint8_t>((0u - half) >> (24 - 8 * i));
        second[18 + i] = static_cast<uint8_t>(half >> (24 - 8 * i));
    }
    std::array<uint8_t, 48> batch{};
    std::copy(first.begin(), first.end(), batch.begin());
    std::copy(second.begin(), second.end(), batch.begin() + 24);
    auto now = std::chrono::steady_clock::now();
    ASSERT_EQ(write(master_fd_, batch.data(), batch.size()), 48);
    auto q = driver.read_aligned(now);
    ASSERT_TRUE(q);
    EXPECT_NEAR(q->angularDistance(Eigen::Quaterniond::Identity()), 0.5, 0.2);
}

INSTANTIATE_TEST_SUITE_P(TimestampUnits, BatchedMcuTest, testing::Values("us", "ms"));

TEST_F(SerialDriverShutdownTest, WorkbenchPersistsSerialShiftAndMode) {
    qd::ConfigManager manager(config_path_.string());
    std::string error;
    EXPECT_NE(manager.to_json().find("\"mcu_timestamp_unit\": \"us\""), std::string::npos);
    ASSERT_TRUE(manager.update_from_json(
        R"({"Serial":{"use_mcu_timestamp":true,"mcu_timestamp_unit":"ms","timeshift_cam_imu":-8.121e-5}})", error));
    auto cfg = YAML::LoadFile(config_path_);
    EXPECT_TRUE(cfg["Serial"]["use_mcu_timestamp"].as<bool>());
    EXPECT_EQ(cfg["Serial"]["mcu_timestamp_unit"].as<std::string>(), "ms");
    EXPECT_NE(manager.to_json().find("\"mcu_timestamp_unit\": \"ms\""), std::string::npos);
    EXPECT_FALSE(manager.update_from_json(R"({"Serial":{"mcu_timestamp_unit":"ns"}})", error));
    EXPECT_EQ(YAML::LoadFile(config_path_)["Serial"]["mcu_timestamp_unit"].as<std::string>(), "ms");
    EXPECT_DOUBLE_EQ(cfg["Serial"]["timeshift_cam_imu"].as<double>(), -8.121e-5);
    EXPECT_FALSE(cfg["timeshift_cam_imu"]);
    EXPECT_NE(manager.to_json().find("\"use_mcu_timestamp\": true"), std::string::npos);
}

TEST(PoseTimeline, RejectsGapsAndClockFallbackDuringCalibration) {
    using namespace std::chrono_literals;
    qd::PoseTimeline history(qd::PoseTimeline::Unit::Milliseconds);
    const auto start = qd::PoseTimeline::Time{} + 1s;
    const auto q = Eigen::Quaterniond::Identity();
    history.push(start, 1, q);
    history.push(start + 20ms, 21, q);
    EXPECT_TRUE(history.covers(start, start + 20ms));
    history.push(start + 45ms, 46, q);
    EXPECT_FALSE(history.covers(start, start + 45ms));
    history.push(start + 50ms, 9000, q);
    EXPECT_FALSE(history.sample(start + 50ms));
    EXPECT_FALSE(history.sample(start));
}

TEST(PoseTimeline, InterpolatesSubMillisecondSamplesAcrossWrap) {
    using namespace std::chrono_literals;
    qd::PoseTimeline history;
    const auto start = qd::PoseTimeline::Time{} + 1s;
    const Eigen::Quaterniond a = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond b(Eigen::AngleAxisd(1, Eigen::Vector3d::UnitZ()));
    history.push(start, 0xffffff06u, a);
    history.push(start + 100us, 0, b);
    history.push(start + 5ms, 250, b);
    const auto mid = history.sample(start + 250us);
    ASSERT_TRUE(mid);
    EXPECT_LT(mid->angularDistance(a.slerp(0.5, b)), 1e-8);
    EXPECT_FALSE(history.sample(start + 501us));
}

TEST_F(SerialDriverShutdownTest, RejectsUnknownTimestampUnitBeforeOpeningPort) {
    std::ofstream(config_path_, std::ios::app)
        << "  use_mcu_timestamp: true\n  mcu_timestamp_unit: ns\n";
    EXPECT_THROW(Serial_driver{config_path_.string()}, std::invalid_argument);
}
