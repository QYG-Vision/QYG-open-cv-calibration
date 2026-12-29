#include "qd_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace qd::qdproto {

namespace {

uint32_t read_u32(const uint8_t* bytes) {
    return (static_cast<uint32_t>(bytes[0]) << 24U)
           | (static_cast<uint32_t>(bytes[1]) << 16U)
           | (static_cast<uint32_t>(bytes[2]) << 8U) | bytes[3];
}

float read_float(const uint8_t* bytes) {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
    const uint32_t bits = read_u32(bytes);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

} // namespace

GimbalFeedbackRadians decode_gimbal_feedback(const QdReceiveFrame& frame) {
    return {
        read_float(frame.roll_raw),
        read_float(frame.pitch_raw),
        read_float(frame.yaw_small_raw),
        read_float(frame.bullet_speed_raw),
        read_u32(frame.mcu_timestamp_raw),
        frame.mode,
        read_float(frame.yaw_velocity_raw),
        read_float(frame.pitch_velocity_raw),
        frame.pose_age_byte,
    };
}

std::optional<QdReceiveFrame> parse_receive_frame(const uint8_t* data, size_t length) {
    if (data == nullptr || length < sizeof(QdReceiveFrame) || data[0] != 0xFE
        || data[sizeof(QdReceiveFrame) - 1] != 0x0D || data[1] > 5) {
        return std::nullopt;
    }
    QdReceiveFrame frame{};
    std::memcpy(&frame, data, sizeof(frame));
    const auto feedback = decode_gimbal_feedback(frame);
    if (!std::isfinite(feedback.roll_radians) || !std::isfinite(feedback.pitch_radians)
        || !std::isfinite(feedback.yaw_radians) || !std::isfinite(feedback.bullet_speed)
        || !std::isfinite(read_float(frame.yaw_large_raw))
        || !std::isfinite(feedback.yaw_actual_vel_rad_s)
        || !std::isfinite(feedback.pitch_actual_vel_rad_s)
        || (frame.referee_flags & 0xF8U) != 0U) {
        return std::nullopt;
    }
    return frame;
}

void QdStreamParser::append(const uint8_t* data, size_t length) {
    if (data == nullptr || length == 0) {
        return;
    }
    buffer_.insert(buffer_.end(), data, data + length);
    if (buffer_.size() > 4096) {
        buffer_.erase(buffer_.begin(), buffer_.end() - 1024);
    }
}

std::optional<QdReceiveFrame> QdStreamParser::pop_frame() {
    constexpr size_t kFrameSize = sizeof(QdReceiveFrame);
    while (buffer_.size() >= kFrameSize) {
        // 滑动窗口：帧头 0xFE，帧尾 0x0D 必须恰好相隔 44 字节。
        const auto head =
            std::find(buffer_.begin(), buffer_.end() - kFrameSize + 1, static_cast<uint8_t>(0xFE));
        if (head == buffer_.end() - kFrameSize + 1) {
            break;
        }
        const size_t index = static_cast<size_t>(std::distance(buffer_.begin(), head));
        if (buffer_[index + kFrameSize - 1] == 0x0D) {
            const auto frame = parse_receive_frame(buffer_.data() + index, kFrameSize);
            if (frame) {
                buffer_.erase(buffer_.begin(),
                              buffer_.begin() + static_cast<long>(index + kFrameSize));
                return frame;
            }
        }
        // 帧尾或载荷不合法，丢弃此候选帧头及前面的噪声，继续搜索。
        buffer_.erase(buffer_.begin(), head + 1);
    }
    // 未找到完整帧：保留尾部可能包含帧头的最后 44 字节，丢弃其余。
    const size_t keep = std::min(buffer_.size(), kFrameSize - 1);
    buffer_.erase(buffer_.begin(), buffer_.end() - static_cast<long>(keep));
    return std::nullopt;
}

size_t QdStreamParser::buffered_size() const {
    return buffer_.size();
}

} // namespace qd::qdproto
