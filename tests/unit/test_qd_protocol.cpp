/**
 * @file test_qd_protocol.cpp
 * @brief 24 字节大端 float32 协议回归：线路字节、弧度/符号、非法值和流同步。
 */
#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "qd_protocol.hpp"

namespace qdproto = qd::qdproto;

namespace {
using Frame = std::array<uint8_t, 24>;

void put_float(Frame& frame, size_t offset, float value) {
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (size_t i = 0; i < 4; ++i) {
        frame[offset + i] = static_cast<uint8_t>(bits >> (24 - 8 * i));
    }
}

// 固定线路样本，不依赖被测解析器生成，避免编码与解码同时出错而互相抵消。
// roll=0.5 rad, pitch=-0.25 rad, yaw=1.25 rad, speed=15.5 m/s, timestamp=0x01020304。
constexpr Frame GOLDEN_FRAME{
    0xA5, 0x05,
    0x3F, 0x00, 0x00, 0x00,
    0xBE, 0x80, 0x00, 0x00,
    0x3F, 0xA0, 0x00, 0x00,
    0x41, 0x78, 0x00, 0x00,
    0x01, 0x02, 0x03, 0x04,
    0x00, 0x5A,
};
} // namespace

TEST(QdProtocol, FrameSizeAndOffsets) {
    EXPECT_EQ(sizeof(qdproto::QdReceiveFrame), 24U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, mode), 1U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, roll_raw), 2U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, pitch_raw), 6U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, yaw_raw), 10U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, bullet_speed_raw), 14U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, mcu_timestamp_raw), 18U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, check_byte), 22U);
    EXPECT_EQ(offsetof(qdproto::QdReceiveFrame, tail_byte), 23U);
}

TEST(QdProtocol, DecodesGoldenBigEndianFrameWithoutScalingOrSignChanges) {
    const auto parsed = qdproto::parse_receive_frame(GOLDEN_FRAME.data(), GOLDEN_FRAME.size());
    ASSERT_TRUE(parsed);
    const auto feedback = qdproto::decode_gimbal_feedback(*parsed);
    EXPECT_EQ(feedback.mode, 5U);
    EXPECT_FLOAT_EQ(feedback.roll_radians, 0.5F);
    EXPECT_FLOAT_EQ(feedback.pitch_radians, -0.25F);
    EXPECT_FLOAT_EQ(feedback.yaw_radians, 1.25F);
    EXPECT_FLOAT_EQ(feedback.bullet_speed, 15.5F);
    EXPECT_EQ(feedback.mcu_timestamp, 0x01020304U);
}

TEST(QdProtocol, PreservesPositivePitchNegativeYawAndFullTimestamp) {
    auto frame = GOLDEN_FRAME;
    put_float(frame, 2, -0.125F);
    put_float(frame, 6, 0.75F);
    put_float(frame, 10, -2.5F);
    for (size_t i = 18; i < 22; ++i) frame[i] = 0xFF;
    const auto parsed = qdproto::parse_receive_frame(frame.data(), frame.size());
    ASSERT_TRUE(parsed);
    const auto feedback = qdproto::decode_gimbal_feedback(*parsed);
    EXPECT_FLOAT_EQ(feedback.roll_radians, -0.125F);
    EXPECT_FLOAT_EQ(feedback.pitch_radians, 0.75F);
    EXPECT_FLOAT_EQ(feedback.yaw_radians, -2.5F);
    EXPECT_EQ(feedback.mcu_timestamp, 0xFFFFFFFFU);
}

TEST(QdProtocol, RejectsBadHeaderTailNullAndShortBuffers) {
    auto frame = GOLDEN_FRAME;
    frame[0] = 0;
    EXPECT_FALSE(qdproto::parse_receive_frame(frame.data(), frame.size()));
    frame = GOLDEN_FRAME;
    frame[23] = 0;
    EXPECT_FALSE(qdproto::parse_receive_frame(frame.data(), frame.size()));
    EXPECT_FALSE(qdproto::parse_receive_frame(nullptr, 24));
    for (size_t length = 0; length < GOLDEN_FRAME.size(); ++length) {
        EXPECT_FALSE(qdproto::parse_receive_frame(GOLDEN_FRAME.data(), length));
    }
    constexpr std::array<uint8_t, 16> LEGACY_FRAME{
        0xFF, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0D};
    EXPECT_FALSE(qdproto::parse_receive_frame(LEGACY_FRAME.data(), LEGACY_FRAME.size()));
}

TEST(QdProtocol, ValidatesModeAndLeavesReservedCheckByteUnused) {
    auto frame = GOLDEN_FRAME;
    frame[22] = 0xAB;
    for (unsigned mode = 0; mode <= 255; ++mode) {
        frame[1] = static_cast<uint8_t>(mode);
        EXPECT_EQ(qdproto::parse_receive_frame(frame.data(), frame.size()).has_value(), mode <= 5);
    }
}

TEST(QdProtocol, RejectsLegacyDelimitersAndRecoversAtNewFrame) {
    for (const int delimiter_mask : {1, 2, 3}) {
        auto legacy = GOLDEN_FRAME;
        if (delimiter_mask & 1) legacy.front() = 0xFF;
        if (delimiter_mask & 2) legacy.back() = 0x0D;
        EXPECT_FALSE(qdproto::parse_receive_frame(legacy.data(), legacy.size()));
        qdproto::QdStreamParser parser;
        parser.append(legacy.data(), legacy.size());
        EXPECT_FALSE(parser.pop_frame());
        parser.append(GOLDEN_FRAME.data(), GOLDEN_FRAME.size());
        const auto parsed = parser.pop_frame();
        ASSERT_TRUE(parsed);
        EXPECT_EQ(qdproto::decode_gimbal_feedback(*parsed).mcu_timestamp, 0x01020304U);
        EXPECT_FALSE(parser.pop_frame());
    }
}

TEST(QdProtocol, RejectsNonfiniteValuesInEveryFloatField) {
    for (const size_t offset : {2U, 6U, 10U, 14U}) {
        for (const float value : {std::numeric_limits<float>::quiet_NaN(),
                                 std::numeric_limits<float>::infinity(),
                                 -std::numeric_limits<float>::infinity()}) {
            auto frame = GOLDEN_FRAME;
            put_float(frame, offset, value);
            EXPECT_FALSE(qdproto::parse_receive_frame(frame.data(), frame.size()));
        }
    }
}

TEST(QdProtocol, StreamParserHandlesEveryFragmentBoundaryAndNoise) {
    constexpr std::array<uint8_t, 3> NOISE{0x12, 0xA5, 0x00};
    for (size_t split = 1; split < GOLDEN_FRAME.size(); ++split) {
        qdproto::QdStreamParser parser;
        parser.append(NOISE.data(), NOISE.size());
        parser.append(GOLDEN_FRAME.data(), split);
        EXPECT_FALSE(parser.pop_frame());
        parser.append(GOLDEN_FRAME.data() + split, GOLDEN_FRAME.size() - split);
        const auto parsed = parser.pop_frame();
        ASSERT_TRUE(parsed) << "split=" << split;
        EXPECT_EQ(qdproto::decode_gimbal_feedback(*parsed).mcu_timestamp, 0x01020304U);
        EXPECT_FALSE(parser.pop_frame());
    }
}

TEST(QdProtocol, StreamParserHandlesStickyFramesAndPayloadDelimiters) {
    auto second = GOLDEN_FRAME;
    second[1] = 2;
    second[18] = 0xA5; // 帧头字节也可能是时间戳载荷。
    second[19] = 0x5A; // 帧尾字节也可能是时间戳载荷。
    qdproto::QdStreamParser parser;
    parser.append(GOLDEN_FRAME.data(), GOLDEN_FRAME.size());
    parser.append(second.data(), second.size());
    const auto first_parsed = parser.pop_frame();
    const auto second_parsed = parser.pop_frame();
    ASSERT_TRUE(first_parsed);
    ASSERT_TRUE(second_parsed);
    EXPECT_EQ(first_parsed->mode, 5U);
    EXPECT_EQ(second_parsed->mode, 2U);
    EXPECT_EQ(qdproto::decode_gimbal_feedback(*second_parsed).mcu_timestamp, 0xA55A0304U);
    EXPECT_FALSE(parser.pop_frame());
}

TEST(QdProtocol, StreamParserSkipsFalseHeaderAndInvalidPayloadThenFindsValidFrame) {
    for (bool invalid_mode : {false, true}) {
        auto bad = GOLDEN_FRAME;
        if (invalid_mode) bad[1] = 6;
        else put_float(bad, 6, std::numeric_limits<float>::quiet_NaN());
        qdproto::QdStreamParser parser;
        const uint8_t false_header = 0xA5;
        parser.append(&false_header, 1);
        parser.append(bad.data(), bad.size());
        parser.append(GOLDEN_FRAME.data(), GOLDEN_FRAME.size());
        const auto parsed = parser.pop_frame();
        ASSERT_TRUE(parsed);
        EXPECT_FLOAT_EQ(qdproto::decode_gimbal_feedback(*parsed).pitch_radians, -0.25F);
        EXPECT_FALSE(parser.pop_frame());
    }
}

TEST(QdProtocol, StreamParserRecoversAfterBufferLimitAndNullAppend) {
    std::vector<uint8_t> noise(8192, 0x55);
    qdproto::QdStreamParser parser;
    parser.append(nullptr, 1);
    parser.append(GOLDEN_FRAME.data(), 0);
    EXPECT_EQ(parser.buffered_size(), 0U);
    parser.append(noise.data(), noise.size());
    EXPECT_LE(parser.buffered_size(), 4096U);
    EXPECT_FALSE(parser.pop_frame());
    EXPECT_LE(parser.buffered_size(), 23U);
    parser.append(GOLDEN_FRAME.data(), GOLDEN_FRAME.size());
    EXPECT_TRUE(parser.pop_frame());
}
