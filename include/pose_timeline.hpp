#pragma once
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

    /// @brief 添加按串口顺序到达的姿态。无 MCU 时间时使用接收时刻。
    void push(Time rx, std::optional<uint32_t> tick, const Eigen::Quaterniond& q) {
        using namespace std::chrono;
        if (!tick) {
            poses_.push_back({rx, q});
        } else {
            const uint32_t delta = *tick - last_tick_; // 模 2^32，允许自然回绕
            // 电控可能长时间重发同一快照，不能在超时后重新给旧姿态打戳。
            if (!poses_.empty() && delta == 0) return;
            if (!poses_.empty() && rx - last_rx_ <= seconds(1)) {
                if (delta > 0x80000000u && last_tick_ - *tick <= 100)
                    return;
                if (delta > 1000)
                    poses_.clear();
            } else {
                poses_.clear();
            }
            if (poses_.empty()) {
                origin_ = rx;
                elapsed_ = milliseconds(0);
            } else {
                elapsed_ += milliseconds(delta);
                // 跟踪最小接收延迟。允许基准每秒上移 1 ms 以适应慢漂移。
                origin_ = std::min(rx - elapsed_, origin_ + microseconds(delta));
            }
            last_rx_ = rx;
            last_tick_ = *tick;
            poses_.push_back({Time(elapsed_), q});
        }
        if (poses_.size() > 5000) poses_.pop_front();
    }

    /// @brief 判断是否需要等待右侧样本。
    bool pending(Time target) const {
        return poses_.empty() || poses_.back().t < target - origin_.time_since_epoch();
    }

    /// @brief 精确命中或在相邻姿态之间插值，拒绝外推及超过 100 ms 的空洞。
    std::optional<Eigen::Quaterniond> sample(Time target) const {
        target -= origin_.time_since_epoch();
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
        first -= origin_.time_since_epoch();
        last -= origin_.time_since_epoch();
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
    Time origin_{}, last_rx_{};
    uint32_t last_tick_{};
    std::chrono::milliseconds elapsed_{};
};
} // namespace qd
