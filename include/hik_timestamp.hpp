#pragma once

#include "hik_sdk_timestamp.hpp"
#include <chrono>
#include <cstdint>
#include <optional>

namespace qd::Device {

/// @brief 按主工程的海康打戳方式估算曝光中点，再映射到姿态插值的单调时钟。
/// @param host_ms 海康帧信息 nHostTimeStamp，主机系统时钟毫秒。
/// @param exposure_us 该相机配置的曝光时长，微秒。
/// @param wall 本机系统时钟读数。
/// @param before 读取 wall 前的单调时钟读数。
/// @param after 读取 wall 后的单调时钟读数。
/// @return 姿态时间轴上的图像时刻，时间戳或曝光参数无效时返回空值。
/// @note 取帧后的时钟读数仅用于坐标转换，姿态查询偏移由串口层另行应用。
inline std::optional<std::chrono::steady_clock::time_point> hik_image_time(
    std::int64_t host_ms,
    double exposure_us,
    std::chrono::system_clock::time_point wall,
    std::chrono::steady_clock::time_point before,
    std::chrono::steady_clock::time_point after
) {
    using namespace std::chrono;
    const auto image_wall = hik_exposure_midpoint(host_ms, exposure_us, wall);
    if (!image_wall || after < before) {
        return std::nullopt;
    }

    // 此处只转换时钟，曝光补偿已在系统时钟上完成。
    const auto steady = before + (after - before) / 2;
    const auto age = duration_cast<steady_clock::duration>(wall - *image_wall);
    if (age >= steady.time_since_epoch()) {
        return std::nullopt;
    }
    return steady - age;
}

} // namespace qd::Device
