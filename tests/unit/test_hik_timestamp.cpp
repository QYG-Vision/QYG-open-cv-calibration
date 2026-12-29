#include "hik_timestamp.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace {
using namespace std::chrono;
using qd::Device::hik_exposure_midpoint;
using qd::Device::hik_image_time;

TEST(HikTimestamp, uses_sdk_stamp_and_subtracts_half_exposure_once) {
    const system_clock::time_point wall(seconds(100));
    const steady_clock::time_point steady(seconds(10));
    // SDK 比本次时钟采样早 6 ms，曝光 3 ms，图像应早 7.5 ms。
    const auto stamp = hik_image_time(
        99994, 3000.0, wall, steady - microseconds(10), steady + microseconds(10)
    );
    ASSERT_TRUE(stamp);
    EXPECT_EQ(*stamp, steady - microseconds(7500));
}

TEST(HikTimestamp, later_buffer_return_does_not_move_the_same_frame) {
    constexpr std::int64_t HOST_MS = 1'790'000'000'000;
    const system_clock::time_point wall { milliseconds(HOST_MS) };
    const steady_clock::time_point steady(seconds(60));
    const auto first = hik_image_time(HOST_MS, 35000.0, wall, steady, steady);
    const auto delay = microseconds(12650);
    const auto later = hik_image_time(
        HOST_MS, 35000.0, wall + delay, steady + delay, steady + delay
    );
    ASSERT_TRUE(first);
    ASSERT_TRUE(later);
    EXPECT_EQ(*first, *later);
    EXPECT_EQ(*first, steady - microseconds(17500));
}

TEST(HikTimestamp, rejects_unusable_sdk_and_clock_samples) {
    const system_clock::time_point wall(seconds(100));
    const steady_clock::time_point steady(seconds(10));
    EXPECT_FALSE(hik_image_time(0, 3000.0, wall, steady, steady));
    EXPECT_FALSE(hik_image_time(1, 3000.0, wall, steady, steady));
    EXPECT_FALSE(hik_image_time(110000, 3000.0, wall, steady, steady));
    EXPECT_FALSE(hik_image_time(99999, -1.0, wall, steady, steady));
    EXPECT_FALSE(hik_image_time(
        99999, std::numeric_limits<double>::quiet_NaN(), wall, steady, steady
    ));
    EXPECT_FALSE(hik_image_time(99999, 3000.0, wall, steady, steady - microseconds(1)));
}

TEST(HikTimestamp, maps_the_same_midpoint_as_the_camera_driver_without_double_compensation) {
    constexpr std::int64_t HOST_MS = 1'790'000'000'000;
    const system_clock::time_point host { milliseconds(HOST_MS) };
    const auto wall = host + microseconds(6300);
    const steady_clock::time_point steady(seconds(60));
    for (const int exposure_us : { 5000, 35000, 3001 }) {
        const auto midpoint = hik_exposure_midpoint(HOST_MS, exposure_us, wall);
        const auto mapped = hik_image_time(
            HOST_MS, exposure_us, wall, steady - microseconds(8), steady + microseconds(8)
        );
        ASSERT_TRUE(midpoint);
        ASSERT_TRUE(mapped);
        // 有些平台的系统时钟只有微秒精度，奇数微秒曝光按该时钟的刻度截断。
        const auto half = duration_cast<system_clock::duration>(nanoseconds(exposure_us * 500));
        EXPECT_EQ(*midpoint, host - half);
        EXPECT_EQ(steady - *mapped, wall - *midpoint);
    }
}

TEST(HikTimestamp, validates_host_milliseconds_before_converting_to_clock_ticks) {
    constexpr std::int64_t HOST_MS = 1'790'000'000'000;
    const system_clock::time_point wall { milliseconds(HOST_MS) };
    EXPECT_TRUE(hik_exposure_midpoint(HOST_MS + 1, 5000.0, wall));
    EXPECT_FALSE(hik_exposure_midpoint(HOST_MS + 2, 5000.0, wall));
    EXPECT_FALSE(hik_exposure_midpoint(std::numeric_limits<std::int64_t>::max(), 5000.0, wall));
    EXPECT_FALSE(hik_exposure_midpoint(HOST_MS, 0.0, wall));
    EXPECT_FALSE(hik_exposure_midpoint(HOST_MS, std::numeric_limits<double>::infinity(), wall));
}

} // namespace
