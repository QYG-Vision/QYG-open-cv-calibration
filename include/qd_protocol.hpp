#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

/**
 * @file qd_protocol.hpp
 * @brief QD 串口协议（45 字节定长帧，与主工程 sentry_protocol.hpp 一致）。
 *
 * 帧头 `0xFE`，帧尾 `0x0D`；多字节字段按大端序传输；裁判标志高五位保留，
 * 同时检查模式范围和所有浮点字段的有限性。
 * 角度为 IEEE 754 float32 弧度，pitch 向下为正，直接用于 odom -> gimbal_link 姿态。
 */

namespace qd {

/// @brief 反馈帧中原始 uint32 采样计数的单位，年龄与标定偏移不受影响。
enum class McuTimestampUnit { Microseconds, Milliseconds };

/// @brief 校验配置中的 MCU 时间戳单位。
/// @param value 配置值 us 或 ms。
/// @return 对应的计数单位。未知值抛出 std::invalid_argument。
inline McuTimestampUnit parse_mcu_timestamp_unit(const std::string& value) {
    if (value == "us")
        return McuTimestampUnit::Microseconds;
    if (value == "ms")
        return McuTimestampUnit::Milliseconds;
    throw std::invalid_argument("Serial.mcu_timestamp_unit 必须为 us 或 ms");
}

/// @brief 将原始计数差转换为实际时长。
/// @param ticks 在原始 uint32 上做模减法后的差值。
/// @param unit 固件使用的计数单位。
/// @return 64 位微秒间隔。
inline std::chrono::microseconds mcu_duration(uint32_t ticks, McuTimestampUnit unit) {
    using namespace std::chrono;
    return unit == McuTimestampUnit::Microseconds ? microseconds(ticks) : milliseconds(ticks);
}

} // namespace qd

namespace qd::qdproto {

#pragma pack(push, 1)
/** @brief QD 电控回传的 45 字节线路帧；多字节字段保留为大端字节数组。 */
struct QdReceiveFrame {
    uint8_t header{0xFE};              // 帧头 0xFE
    uint8_t mode{0};                   // 视觉任务和敌方颜色
    uint8_t roll_raw[4]{};             // float32，rad，大端
    uint8_t pitch_raw[4]{};            // float32，rad，向下为正，大端
    uint8_t yaw_large_raw[4]{};        // 大 yaw，rad
    uint8_t yaw_small_raw[4]{};        // float32，rad，向左为正，大端
    uint8_t bullet_speed_raw[4]{};     // float32，m/s，大端
    uint8_t mcu_timestamp_raw[4]{};    // 大端 uint32，微秒计数，旧固件可选毫秒
    uint8_t yaw_velocity_raw[4]{};     // 小 yaw 角速度，rad/s
    uint8_t pitch_velocity_raw[4]{};   // pitch 角速度，rad/s
    uint8_t pose_age_byte{};           // 0xFF 表示姿态无效
    uint8_t barrel_heat_raw[2]{};
    uint8_t heat_limit_raw[2]{};
    uint8_t cooling_value_raw[2]{};
    uint8_t referee_flags{};
    uint8_t heat_age_raw[2]{};         // 热量年龄，ms
    uint8_t tail_byte{0x0D};           // 帧尾 0x0D
};
#pragma pack(pop)

static_assert(sizeof(QdReceiveFrame) == 45);
static_assert(offsetof(QdReceiveFrame, mode) == 1);
static_assert(offsetof(QdReceiveFrame, roll_raw) == 2);
static_assert(offsetof(QdReceiveFrame, pitch_raw) == 6);
static_assert(offsetof(QdReceiveFrame, yaw_large_raw) == 10);
static_assert(offsetof(QdReceiveFrame, yaw_small_raw) == 14);
static_assert(offsetof(QdReceiveFrame, bullet_speed_raw) == 18);
static_assert(offsetof(QdReceiveFrame, mcu_timestamp_raw) == 22);
static_assert(offsetof(QdReceiveFrame, yaw_velocity_raw) == 26);
static_assert(offsetof(QdReceiveFrame, pitch_velocity_raw) == 30);
static_assert(offsetof(QdReceiveFrame, pose_age_byte) == 34);
static_assert(offsetof(QdReceiveFrame, barrel_heat_raw) == 35);
static_assert(offsetof(QdReceiveFrame, heat_limit_raw) == 37);
static_assert(offsetof(QdReceiveFrame, cooling_value_raw) == 39);
static_assert(offsetof(QdReceiveFrame, referee_flags) == 41);
static_assert(offsetof(QdReceiveFrame, heat_age_raw) == 42);
static_assert(offsetof(QdReceiveFrame, tail_byte) == 44);

/** @brief 与主工程 TF 同号的云台反馈，角度为 rad，弹速为 m/s，时间戳保留原始计数。 */
struct GimbalFeedbackRadians {
    float roll_radians{0.0F};
    float pitch_radians{0.0F};
    float yaw_radians{0.0F}; // 仅使用小 yaw
    float bullet_speed{0.0F};
    uint32_t mcu_timestamp{0};
    uint8_t mode{0};
    float yaw_actual_vel_rad_s{0.0F};
    float pitch_actual_vel_rad_s{0.0F};
    uint8_t yaw_age{0}; // 来自姿态年龄字节，低七位仍以毫秒计

    /// @brief 判断快照是否可用于姿态插值。
    /// @return 姿态无效或年龄超限时为 false。
    bool pose_valid() const { return yaw_age != 0xFF; }
};

/**
 * @brief 解码 QD 大端浮点反馈，不进行定点缩放、角度换算或 pitch 取负。
 * @param frame 经 parse_receive_frame 校验的 QD 电控回传帧。
 * @return 与电控和主工程 TF 同号的反馈。
 */
GimbalFeedbackRadians decode_gimbal_feedback(const QdReceiveFrame& frame);

/**
 * @brief 校验帧头尾、长度、mode 0～5、裁判保留位及全部浮点字段有限性。
 * @param data 以帧头 0xFE 开头的缓冲区。
 * @param length 缓冲区长度。
 * @return 首个 45 字节通过校验时返回回传帧，否则返回空值。
 */
std::optional<QdReceiveFrame> parse_receive_frame(const uint8_t* data, size_t length);

/**
 * @brief 从可能包含噪声和分片数据的字节流中提取 QD 回传帧。
 * @details 对齐 QD 工程 FixedPacketTool 的同步策略：滑动窗口检查
 *          `buf[i] == 0xFE && buf[i+44] == 0x0D`，并校验载荷；缓存上限 4096 字节，
 *          超限时保留尾部 1045 字节。
 */
class QdStreamParser {
public:
    /** @brief 追加一段串口数据到解析缓存。 */
    void append(const uint8_t* data, size_t length);
    /** @brief 弹出下一帧完整且通过载荷校验的回传帧。 */
    std::optional<QdReceiveFrame> pop_frame();
    /** @brief 返回当前缓存中的字节数。 */
    size_t buffered_size() const;

private:
    std::vector<uint8_t> buffer_;
};

} // namespace qd::qdproto
