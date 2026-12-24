#include "hik_timestamp.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace {
using namespace std::chrono;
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

} // namespace
