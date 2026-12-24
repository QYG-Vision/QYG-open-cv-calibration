#pragma once
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <optional>

// 嵌套在轮腿仓库时直接使用主工程实现，独立部署保留相同算法。
#if __has_include("../../src/rm_utils/include/rm_utils/time_synchronizer.hpp")
#include "../../src/rm_utils/include/rm_utils/time_synchronizer.hpp"
#else
#include "leg_time_synchronizer.hpp"
#endif

namespace qd {
/// @brief 按轮腿在线同步结果保存姿态，后续样本不改变已入队的时间。
class PoseTimeline {
public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;

    /// @brief 保留原始接收时间与采样计数，供复查时钟映射。
    struct Pose {
        Time t;
        Eigen::Quaterniond q;
        Time rx;
        std::optional<uint32_t> tick;
    };

    /// @brief 返回已接受的姿态历史，时间均为 PC 单调时钟。
    const std::deque<Pose>& samples() const { return poses_; }

    /// @brief 用轮腿同步器确定本帧采样时间，拒绝重复及非递增的姿态。
    /// @param rx 收到完整反馈帧的单调时间。
    /// @param tick 姿态采样计数（毫秒），空值表示仅使用接收时间。
    /// @param q 与采样计数对应的云台姿态。
    /// @param pc_sec 与 rx 同时刻的 PC 系统秒数，离线测试可省略。
    void push(Time rx, std::optional<uint32_t> tick, const Eigen::Quaterniond& q,
              std::optional<double> pc_sec = std::nullopt) {
        using namespace std::chrono;
        Time stamp = rx;
        if (tick) {
            const double now = pc_sec.value_or(duration<double>(rx.time_since_epoch()).count());
            const double mapped = sync_.sync(*tick, now, false);
            if (last_mapped_ && mapped <= *last_mapped_) return;
            last_mapped_ = mapped;
            // 与轮腿默认 max_timestamp_age 一致。异常段不用于标定插值。
            if (now - mapped > 0.2 || mapped - now > 0.2) {
                sync_.reset();
                last_mapped_.reset();
                poses_.clear();
                return;
            }
            // 在线同步和 ROS 使用同一系统时间基准，插值时与海康图像统一到单调时钟。
            stamp = pc_sec ? rx - duration_cast<Clock::duration>(duration<double>(now - mapped))
                           : Time(duration_cast<Clock::duration>(duration<double>(mapped)));
        }
        if (!poses_.empty() && stamp <= poses_.back().t) return;
        poses_.push_back({stamp, q, rx, tick});
        if (poses_.size() > 5000) poses_.pop_front();
    }

    /// @brief 判断是否需要等待右侧样本。
    bool pending(Time target) const {
        return poses_.empty() || poses_.back().t < target;
    }

    /// @brief 精确命中或在相邻姿态之间插值，拒绝外推及超过 100 ms 的空洞。
    std::optional<Eigen::Quaterniond> sample(Time target) const {
        auto b = std::lower_bound(poses_.begin(), poses_.end(), target,
                                  [](const Pose& p, Time t) { return p.t < t; });
        if (b == poses_.end()) return {};
        if (b->t == target) return b->q;
        if (b == poses_.begin()) return {};
        auto a = b - 1;
        const auto span = b->t - a->t;
        if (span > std::chrono::milliseconds(100)) return {};
        const double k = double((target - a->t).count()) / span.count();
        return a->q.slerp(k, b->q).normalized();
    }

    /// @brief 检查主机时间区间是否完整覆盖，动态标定拒绝跨越缺包的插值。
    /// @param first 区间起点（含）。
    /// @param last 区间终点（含）。
    /// @return 两端均有姿态且中间没有超过 20 ms 的空洞时为真。
    bool covers(Time first, Time last) const {
        if (poses_.empty() || first > last || first < poses_.front().t || last > poses_.back().t)
            return false;
        auto it = std::upper_bound(poses_.begin(), poses_.end(), first,
                                   [](Time t, const Pose& p) { return t < p.t; });
        while (it != poses_.end() && (it - 1)->t < last) {
            if (it->t - (it - 1)->t > std::chrono::milliseconds(20)) return false;
            ++it;
        }
        return true;
    }

    /// @brief 兼容原 read 接口的最近姿态。
    Eigen::Quaterniond latest() const {
        return poses_.empty() ? Eigen::Quaterniond::Identity() : poses_.back().q;
    }

private:
    std::deque<Pose> poses_;
    utils::TimeSynchronizer sync_;
    std::optional<double> last_mapped_;
};
} // namespace qd
