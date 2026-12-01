#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace sysu219_guide_controller {

// Time-weighted mean of signed world XY (m/s) and yaw (rad/s), followed by a fixed low-pass.
class CycleRateFilter {
public:
    void reset() {
        next_ = count_ = 0;
        seeded_ = false;
    }

    std::optional<Eigen::Vector3d> update(const Eigen::Vector3d& rate, std::int64_t time_ns) {
        const auto capacity = history_.size();
        Eigen::Vector3d integral = Eigen::Vector3d::Zero();
        double dt = 0.;
        if (count_ > 0) {
            const auto& last = history_[(next_ + capacity - 1) % capacity];
            if (time_ns <= last.time_ns) {
                reset();
            } else {
                dt = static_cast<double>(time_ns - last.time_ns) * kSecondsPerNanosecond;
                integral = last.integral + 0.5 * dt * (last.rate + rate);
            }
        }
        history_[next_] = {time_ns, rate, integral};
        next_ = (next_ + 1) % capacity;
        count_ = std::min(count_ + 1, capacity);

        const auto oldest = (next_ + capacity - count_) % capacity;
        const auto sample = [&](std::size_t i) -> const Sample& { return history_[(oldest + i) % capacity]; };
        const auto target_ns = time_ns - kWindowNs;
        if (target_ns < sample(0).time_ns) {
            seeded_ = false;
            return std::nullopt;
        }
        std::size_t left = 0, right = count_ - 1;
        while (right - left > 1) {
            const auto middle = left + (right - left) / 2;
            if (sample(middle).time_ns <= target_ns) left = middle;
            else right = middle;
        }
        const auto& before = sample(left);
        const auto& after = sample(right);
        const auto partial_ns = target_ns - before.time_ns;
        const double fraction = static_cast<double>(partial_ns) / static_cast<double>(after.time_ns - before.time_ns);
        const Eigen::Vector3d boundary_rate = before.rate + fraction * (after.rate - before.rate);
        const double partial_s = static_cast<double>(partial_ns) * kSecondsPerNanosecond;
        const Eigen::Vector3d boundary_integral = before.integral + 0.5 * partial_s * (before.rate + boundary_rate);
        const Eigen::Vector3d mean = (integral - boundary_integral) / (kWindowNs * kSecondsPerNanosecond);

        if (!seeded_) {
            filtered_rate_ = mean;
            seeded_ = true;
        } else {
            const double alpha = -std::expm1(-dt / kTimeConstantS);
            filtered_rate_ += alpha * (mean - filtered_rate_);
        }
        return filtered_rate_;
    }

private:
    struct Sample {
        std::int64_t time_ns;
        Eigen::Vector3d rate;
        Eigen::Vector3d integral;
    };
    static constexpr std::int64_t kWindowNs = 5'000'000'000;
    static constexpr double kSecondsPerNanosecond = 1.0e-9;
    static constexpr double kTimeConstantS = 1.0;
    // Both callers feed one sample per 20 ms inference bin.
    std::array<Sample, 256> history_{};
    std::size_t next_ = 0, count_ = 0;
    bool seeded_ = false;
    Eigen::Vector3d filtered_rate_ = Eigen::Vector3d::Zero();
};

}  // namespace sysu219_guide_controller
