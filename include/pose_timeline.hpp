#pragma once
#include "qd_protocol.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

// 嵌套构建直接使用主工程的同步器，独立构建使用同一版实现。
#if __has_include("../../src/rm_utils/include/rm_utils/time_synchronizer.hpp")
#include "../../src/rm_utils/include/rm_utils/time_synchronizer.hpp"
#else
#ifndef QD_UTILS_TIME_SYNCHRONIZER_HPP_
#define QD_UTILS_TIME_SYNCHRONIZER_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace qd::utils {

/** @brief 展开 MCU 计数，用低延迟样本和时钟频率比估计采样时刻。 */
class TimeSynchronizer {
public:
    /// 同一份状态同时决定姿态入队、TF 发布和解算反馈是否可用。
    enum class Status : uint8_t {
        NORMAL = 0,
        DUPLICATE = 1,
        OUT_OF_ORDER = 2,
        RESET = 3,
        STALE = 4,
        INVALID = 5,
    };

    struct Result {
        Status status;
        int64_t stamp_ns;  // 主机系统时间，未加标定偏移
        int64_t steady_ns; // 同一采样点的单调时间

        /// @brief 只有已对齐的新姿态可以更新下游状态。
        bool accepted() const {
            return status == Status::NORMAL || status == Status::RESET;
        }
    };

    /// 一次 read 的接收时间和有效快照范围，两个时钟均为纳秒。
    struct Batch {
        int64_t wall_ns;
        int64_t steady_ns;
        bool microseconds;
        int64_t max_age_ns = 200'000'000;
        std::optional<uint32_t> newest {};

        /** @brief 在原始计数上按模差选最新快照，忽略批尾乱序帧。 */
        void include(uint32_t tick) {
            if (!newest || tick - *newest < 0x80000000U) {
                newest = tick;
            }
        }
    };

    /**
     * @brief 按批次还原采样间隔，在单调时钟上对时，再投影到系统时间。
     * @param tick 通过协议和姿态年龄校验的原始计数，零为有效值。
     * @param batch 已包含本次读取全部有效计数，按收包顺序逐帧调用。
     * @return 状态和双时钟采样点。未接受的姿态只保留收包时间用于诊断。
     */
    Result observe(uint32_t tick, const Batch& batch) {
        const auto rejected = [&](Status status) {
            return Result { status, batch.wall_ns, batch.steady_ns };
        };
        if (!batch.newest || batch.max_age_ns <= 0) {
            return rejected(Status::INVALID);
        }
        const int64_t lag_ns =
            int64_t(*batch.newest - tick) * (batch.microseconds ? 1000 : 1'000'000);
        if (lag_ns > batch.max_age_ns) {
            return rejected(Status::OUT_OF_ORDER);
        }

        // 校时不改变 MCU 序列。保留上次计数，直到下一个新快照才切换时间段。
        const int64_t offset = batch.wall_ns - batch.steady_ns;
        if (wall_offset_ns_ && (std::abs(offset - *wall_offset_ns_) > 10'000'000
                                || batch.wall_ns < last_wall_ns_)) {
            clock_jump_ = true;
        }
        wall_offset_ns_ = offset;
        last_wall_ns_ = batch.wall_ns;
        const int64_t mapped = sync_to_ns(tick, batch.steady_ns - lag_ns, batch.microseconds);
        const int64_t age = batch.steady_ns - mapped;
        if (stale_ || age < 0 || age > batch.max_age_ns) {
            // 冻结时不能 reset() 丢失最后计数，否则下一个重复帧会被误认为已恢复。
            stale_ = true;
            return rejected(Status::STALE);
        }
        if (status_ == Status::DUPLICATE || status_ == Status::OUT_OF_ORDER) {
            return rejected(status_);
        }
        if (last_sample_ns_ && mapped <= *last_sample_ns_) {
            return rejected(Status::OUT_OF_ORDER);
        }
        const int64_t stamp = batch.wall_ns - age;
        if (last_stamp_ns_ && stamp <= *last_stamp_ns_ && !clock_jump_) {
            return rejected(Status::OUT_OF_ORDER);
        }
        last_sample_ns_ = mapped;
        last_stamp_ns_ = stamp;
        if (clock_jump_) {
            clock_jump_ = false;
            status_ = Status::RESET;
        }
        return { status_, stamp, mapped };
    }

    /** @brief 清除时钟映射，下一份有效快照重新建立基准。 */
    void reset() {
        *this = TimeSynchronizer {};
    }

    /**
     * @brief 将 MCU 的微秒计数映射到主机纳秒时间，避免绝对秒数的浮点舍入误差。
     * @param mcu_us 原始 uint32 微秒计数。
     * @param receive_ns 主机收到该帧的时间，单位纳秒。
     * @return 同步后的主机采样时刻，单位纳秒。
     * @note 同一实例应持续使用此接口，改用绝对秒接口前须 reset()。
     */
    int64_t sync_us_to_ns(uint32_t mcu_us, int64_t receive_ns) {
        return sync_to_ns(mcu_us, receive_ns, true);
    }

    /**
     * @brief 按任务配置将原始采样计数映射到主机纳秒时间。
     * @param tick 未缩放的 MCU 计数，保留原始回绕周期。
     * @param receive_ns 主机收到该帧的时间，单位纳秒。
     * @param is_timestamp_us 微秒计数传 true，旧毫秒计数传 false。
     * @return 同步后的采样时刻，单位纳秒。
     * @note 切换单位或时钟基准前须 reset()。
     */
    int64_t sync_to_ns(uint32_t tick, int64_t receive_ns, bool is_timestamp_us) {
        if (!initialized_) {
            origin_ns_ = receive_ns;
        }
        const double relative_sec = (receive_ns - origin_ns_) * 1e-9;
        const double synced_sec = sync(tick, relative_sec, is_timestamp_us);
        return origin_ns_ + std::llround(synced_sec * 1e9);
    }

    /**
     * @brief 将一份 MCU 快照的原始计数同步到 PC 时钟。
     * @param raw_mcu_timestamp 未缩放的 uint32 计数，0 也是合法值。
     * @param current_pc_time_sec 收到该帧的 PC 时间，单位秒。
     * @param is_timestamp_us 微秒协议传 true，旧毫秒协议传 false。
     * @return PC 时钟上的采样时间（秒），重复或单次乱序时保留上次结果。
     * @note 同一条时间轴必须使用相同单位，相邻有效采样间隔应小于半个回绕周期。
     */
    double
    sync(uint32_t raw_mcu_timestamp, double current_pc_time_sec, bool is_timestamp_us = false) {
        if (!initialized_) {
            return anchor(raw_mcu_timestamp, current_pc_time_sec);
        }

        // 先在原始 32 位计数上作模减法，再换算单位。微秒计数每 4294.967296 秒回绕。
        const uint32_t ticks = raw_mcu_timestamp - last_tick_;
        if (ticks >= 0x80000000U) {
            // 只有新序列本身连续前进三次才确认重启，重复的旧包不能累积次数。
            status_ = Status::OUT_OF_ORDER;
            const uint32_t advance = raw_mcu_timestamp - backward_tick_;
            if (backward_jump_count_ == 0 || advance >= 0x80000000U) {
                backward_jump_count_ = 1;
            } else if (advance != 0) {
                ++backward_jump_count_;
            }
            backward_tick_ = raw_mcu_timestamp;
            if (backward_jump_count_ < 3) {
                return expected_pc_time_;
            }
            return anchor(raw_mcu_timestamp, current_pc_time_sec);
        }
        backward_jump_count_ = 0;
        if (ticks == 0) {
            status_ = Status::DUPLICATE;
            return expected_pc_time_;
        }
        if (stale_ || clock_jump_) {
            return anchor(raw_mcu_timestamp, current_pc_time_sec);
        }
        status_ = Status::NORMAL;

        const uint64_t step_us = is_timestamp_us ? ticks : uint64_t { ticks } * 1000;
        const double pc_delta = current_pc_time_sec - last_receive_time_;
        // 重启也可能表现为很大的正向差值。只比较相邻两份快照的间隔。
        if (step_us > 2'000'000 && step_us * 1e-6 > pc_delta * 4.0 + 1.0) {
            return anchor(raw_mcu_timestamp, current_pc_time_sec);
        }

        last_tick_ = raw_mcu_timestamp;
        last_receive_time_ = current_pc_time_sec;
        elapsed_us_ += step_us;
        expected_pc_time_ = anchor_pc_time_ + elapsed_us_ * 1e-6 * skew_;

        // 提前到达的帧刷新延迟下界。排队帧沿用原基准，只按真实经过的时间微调频率比。
        const double dt = std::max(0.0, pc_delta);
        const double jitter = current_pc_time_sec - expected_pc_time_;
        if (jitter < 0.0) {
            elapsed_us_ = 0;
            anchor_pc_time_ = current_pc_time_sec;
            expected_pc_time_ = current_pc_time_sec;
            skew_ += jitter * 0.05 * dt;
        } else {
            skew_ += 1e-5 * dt;
        }
        skew_ = std::clamp(skew_, 0.9995, 1.0005);
        return expected_pc_time_;
    }

private:
    /**
     * @brief 在启动或 MCU 计数跳变后重新对齐两端时钟。
     * @param tick 当前快照的原始计数。
     * @param pc_time_sec PC 接收时间，单位秒。
     * @return 新基准对应的 PC 时间，单位秒。
     */
    double anchor(uint32_t tick, double pc_time_sec) {
        status_ = initialized_ ? Status::RESET : Status::NORMAL;
        stale_ = false;
        initialized_ = true;
        last_tick_ = tick;
        elapsed_us_ = 0;
        backward_jump_count_ = 0;
        skew_ = 1.0;
        anchor_pc_time_ = pc_time_sec;
        last_receive_time_ = pc_time_sec;
        expected_pc_time_ = pc_time_sec;
        return pc_time_sec;
    }

    Status status_ = Status::INVALID;
    std::optional<int64_t> wall_offset_ns_;
    std::optional<int64_t> last_sample_ns_;
    std::optional<int64_t> last_stamp_ns_;
    int64_t last_wall_ns_ = 0;
    uint32_t backward_tick_ = 0;
    bool stale_ = false;
    bool clock_jump_ = false;
    bool initialized_ = false;
    int64_t origin_ns_ = 0;
    uint32_t last_tick_ = 0;
    uint64_t elapsed_us_ = 0; // 自低延迟基准以来的展开时间
    uint8_t backward_jump_count_ = 0;
    double skew_ = 1.0;
    double anchor_pc_time_ = 0.0;
    double last_receive_time_ = 0.0;
    double expected_pc_time_ = 0.0;
};

} // namespace qd::utils

#endif // QD_UTILS_TIME_SYNCHRONIZER_HPP_
#endif

namespace qd {
/// @brief 按主工程的时钟映射保存姿态，后续样本不改变已入队的时间。
class PoseTimeline {
public:
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    using WallTime = std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds>;

    /// @brief 一条姿态时间轴始终按同一单位解读原始计数。
    /// @param unit 当前串口任务选用的 MCU 时间戳单位。
    explicit PoseTimeline(McuTimestampUnit unit = McuTimestampUnit::Microseconds): unit_(unit) {}

    /// @brief 返回本任务使用的原始计数单位，供工作台标注最近一帧。
    McuTimestampUnit unit() const {
        return unit_;
    }

    /// @brief 一次串口读取中的有效姿态，保留 32 位原始计数。
    struct McuPose {
        uint32_t tick;
        Eigen::Quaterniond q;
    };

    /// @brief 保留原始接收时间与采样计数，供复查时钟映射。
    struct Pose {
        Time t;
        Eigen::Quaterniond q;
        Time rx;
        std::optional<uint32_t> tick;
        bool starts_segment = false;
    };

    /// @brief 返回已接受的姿态历史，时间均为 PC 单调时钟。
    const std::deque<Pose>& samples() const {
        return poses_;
    }

    /// @brief 按同批 MCU 间隔还原各帧的收包时刻，已入队姿态的时间不变。
    /// @param rx 主机完成本次读取的单调时间。
    /// @param wall 与 rx 对应的主机系统时钟。
    /// @param batch 按接收顺序排列的有效快照。
    void push_batch(Time rx, WallTime wall, const std::vector<McuPose>& batch) {
        using namespace std::chrono;
        if (batch.empty())
            return;
        utils::TimeSynchronizer::Batch timing {
            wall.time_since_epoch().count(),
            duration_cast<nanoseconds>(rx.time_since_epoch()).count(),
            unit_ == McuTimestampUnit::Microseconds
        };
        for (const auto& pose: batch)
            timing.include(pose.tick);
        for (const auto& pose: batch)
            append(rx, pose.tick, pose.q, timing);
    }

    /// @brief 记录单个样本。无 MCU 计数时使用主机单调接收时间。
    /// @param rx 收到完整反馈帧的单调时间。
    /// @param tick 原始姿态采样计数，零为有效值。
    /// @param q 与采样计数对应的云台姿态。
    void push(Time rx, std::optional<uint32_t> tick, const Eigen::Quaterniond& q) {
        using namespace std::chrono;
        const auto now = duration_cast<nanoseconds>(rx.time_since_epoch()).count();
        utils::TimeSynchronizer::Batch timing { now, now, unit_ == McuTimestampUnit::Microseconds };
        if (tick)
            timing.include(*tick);
        append(rx, tick, q, timing);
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
        if (b->t == target)
            return b->q;
        if (b == poses_.begin() || b->starts_segment) return {};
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
            if (it->starts_segment || it->t - (it - 1)->t > std::chrono::milliseconds(20))
                return false;
            ++it;
        }
        return true;
    }

    /// @brief 兼容原 read 接口的最近姿态。
    Eigen::Quaterniond latest() const {
        return poses_.empty() ? Eigen::Quaterniond::Identity() : poses_.back().q;
    }

private:
    /// @brief 使用与 ROS 相同的批次及异常判定，只把新快照的单调时间用于插值。
    /// @param rx 本批收包时刻。
    /// @param tick 原始采样计数，主机收包时间模式下为空。
    /// @param q 该帧姿态。
    /// @param timing 同一批次的接收时间和最新有效计数。
    void append(
        Time rx,
        std::optional<uint32_t> tick,
        const Eigen::Quaterniond& q,
        const utils::TimeSynchronizer::Batch& timing
    ) {
        using namespace std::chrono;
        using Status = utils::TimeSynchronizer::Status;
        Time stamp = rx;
        bool starts_segment = false;
        if (tick) {
            const auto result = sync_.observe(*tick, timing);
            if (!result.accepted()) {
                // 冻结的重复帧不能改写历史。新计数仍严重超龄时，丢弃失效的映射段。
                if (result.status == Status::STALE && !poses_.empty() && poses_.back().tick != tick)
                    poses_.clear();
                return;
            }
            stamp = Time(duration_cast<Time::duration>(nanoseconds(result.steady_ns)));
            starts_segment = result.status == Status::RESET;
            if (!poses_.empty() && poses_.back().tick) {
                const uint32_t delta = *tick - *poses_.back().tick;
                starts_segment = starts_segment || mcu_duration(delta, unit_) > seconds(1);
            }
        }
        if (!poses_.empty() && stamp <= poses_.back().t)
            return;
        poses_.push_back({ stamp, q, rx, tick, starts_segment });
        // 动态标定保留 12 秒图像，姿态还需覆盖两侧搜索窗口。条数只作异常流量保护。
        while (stamp - poses_.front().t > seconds(15) || poses_.size() > 65536)
            poses_.pop_front();
    }

    std::deque<Pose> poses_;
    McuTimestampUnit unit_;
    utils::TimeSynchronizer sync_;
};
} // namespace qd
