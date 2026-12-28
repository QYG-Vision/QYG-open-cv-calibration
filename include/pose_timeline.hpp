#pragma once
#include "rm_utils/time_synchronizer.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <optional>

namespace qd {
/// @brief 单线程姿态历史。用同一个主机时间基准解释缓存中的全部 MCU 时刻。
class PoseTimeline {
public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;

    using Unit = utils::TimeSynchronizer::Unit;

    /// @brief 一个姿态历史只接受同一单位的 MCU 计数。
    explicit PoseTimeline(Unit unit = Unit::Microseconds) : sync_(unit) {}

    /// @brief 添加一份步兵姿态。未启用 MCU 同步时使用接收时刻，零计数回退帧不参与标定。
    /// @param rx 本批串口数据的主机接收时刻。
    /// @param tick 姿态解算后的原始发布计数（默认微秒），未启用 MCU 同步时传空。
    /// @param q 该次采样对应的单位四元数。
    void push(Time rx, std::optional<uint32_t> tick, const Eigen::Quaterniond& q) {
        using namespace std::chrono;
        using State = utils::TimeSynchronizer::State;
        Time stamp = rx;
        if (tick) {
            const auto mapped = sync_.map_pose(*tick, duration<double>(rx.time_since_epoch()).count());
            if (mapped.state == State::Reordered || mapped.state == State::Duplicate) return;
            if (mapped.state == State::Fallback) {
                if (*tick != 0) poses_.clear();
                return;
            }
            if (mapped.state == State::Restart) poses_.clear();
            stamp = Time(round<Clock::duration>(duration<double>(mapped.seconds)));
        }
        if (!poses_.empty() && stamp <= poses_.back().t) return;
        poses_.push_back({stamp, q});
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
    struct Pose { Time t; Eigen::Quaterniond q; };
    std::deque<Pose> poses_;
    utils::TimeSynchronizer sync_;
};
} // namespace qd
