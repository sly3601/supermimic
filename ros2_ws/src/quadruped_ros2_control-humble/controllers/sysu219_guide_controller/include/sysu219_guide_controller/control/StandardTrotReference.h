#pragma once

#include "sysu219_guide_controller/control/LocalGaitReference.h"
#include "sysu219_guide_controller/gait/WaveGenerator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace sysu219_guide_controller {

class StandardTrotReference {
public:
    void reset() {
        reference_.reset();
        preview_contacts_.fill(1);
        corrective_swing_.fill(false);
        was_moving_ = false;
        recovery_steps_left_ = 0;
        recovery_deadline_ns_ = 0;
        last_motion_.setZero();
        recovery_command_.setZero();
        posture_offset_m_ = 0.0;
        policy_command_.setZero();
    }

    // Advance the reference at the same 50 Hz as actor inference.
    std::array<float, 26> step(const Eigen::Vector3d& requested_command, const WaveGenerator& wave,
                               std::int64_t policy_ns,
                               double heading_com_x = std::numeric_limits<double>::quiet_NaN(),
                               bool settle_ready = false, double joint_error_rad = 0.0) {
        const auto current = wave.sampleSynchronizedTrot(policy_ns);
        const auto next = wave.sampleSynchronizedTrot(policy_ns + kPolicyPeriodNs);
        advanceMotionCommand(requested_command);
        const auto& command = policy_command_;
        const bool moving = (command.array() != 0.0).any();
        if (!requested_command.isZero(0.0)) last_motion_ = requested_command;
        if (moving || policy_ns > recovery_deadline_ns_) recovery_steps_left_ = 0;
        if (!moving && was_moving_) {
            recovery_steps_left_ = 0;  // Slot 5 finishes the active swing without corrective steps.
            recovery_deadline_ns_ = policy_ns + 1'500'000'000;
        }
        was_moving_ = moving;
        const bool all_support = std::all_of(preview_contacts_.begin(), preview_contacts_.end(),
                                             [](int value) { return value != 0; });
        if (recovery_steps_left_ == 2 && all_support && settle_ready && joint_error_rad <= 0.10)
            recovery_steps_left_ = 0;
        const bool recovery_liftoff_allowed = recovery_steps_left_ > 0 &&
            !moving && all_support && settle_ready;
        const auto nominal = reference_.standingReference();

        bool active = moving;
        bool recovery_liftoff = false;
        for (std::size_t leg = 0; leg < preview_contacts_.size(); ++leg) {
            // While stopped, finish any existing swing but do not lift the next pair.
            const bool previous_support = preview_contacts_[leg] != 0;
            const bool support = next.contact[leg] || (previous_support &&
                !((moving || recovery_liftoff_allowed) && current.contact[leg]));
            if (previous_support && !support) {
                corrective_swing_[leg] = recovery_liftoff_allowed;
                recovery_liftoff |= corrective_swing_[leg];
            } else if (support) {
                corrective_swing_[leg] = false;
            }
            preview_contacts_[leg] = support;
            active = active || !support;
        }
        if (recovery_liftoff) --recovery_steps_left_;
        recovery_command_.setZero();
        if (!moving && std::any_of(corrective_swing_.begin(), corrective_swing_.end(),
                                   [](bool value) { return value; })) {
            const double divisor = std::max({1.0, last_motion_.head<2>().norm() / 0.018,
                                             std::abs(last_motion_.z()) / 0.04});
            recovery_command_ = last_motion_ / divisor;
        }
        const auto& reference_command = recovery_command_.isZero(0.0) ? command : recovery_command_;
        auto result = reference_.stepSynchronized(reference_command, current.cycle, next.contact, next.phase,
                                               kPolicyPeriod, wave.get_t_stance(), wave.get_t_swing());
        for (std::size_t leg = 0; leg < preview_contacts_.size(); ++leg) {
            const std::size_t index = 3 * leg;
            if (preview_contacts_[leg]) {
                result[4 + index] = nominal[4 + index];
                result[16 + index] = 0.f;
            } else if (corrective_swing_[leg]) {
                result[2 + index] = nominal[2 + index];
                result[3 + index] = nominal[3 + index];
                result[4 + index] = nominal[4 + index] + 0.5f * (result[4 + index] - nominal[4 + index]);
                result[14 + index] = result[15 + index] = 0.f;
                result[16 + index] *= 0.5f;
            }
        }
        if (!active) result = nominal;
        addPostureOffset(result, moving, heading_com_x);
        return result;
    }

    const std::array<int, 4>& previewContacts() const { return preview_contacts_; }
    const Eigen::Vector3d& recoveryCommand() const { return recovery_command_; }
    const Eigen::Vector3d& policyCommand() const { return policy_command_; }

private:
    void advanceMotionCommand(const Eigen::Vector3d& requested) {
        constexpr double kPlanarAcceleration = 0.50;  // m/s²
        constexpr double kYawAcceleration = 0.75;  // rad/s²
        const Eigen::Vector3d delta = requested - policy_command_;
        const double remaining_time = std::max(delta.head<2>().norm() / kPlanarAcceleration,
                                               std::abs(delta.z()) / kYawAcceleration);
        if (remaining_time <= kPolicyPeriod) {
            policy_command_ = requested;
        } else {
            policy_command_ += (kPolicyPeriod / remaining_time) * delta;
        }
    }

    void addPostureOffset(std::array<float, 26>& result, bool moving, double heading_com_x) {
        const double desired = moving && std::isfinite(heading_com_x)
            ? std::clamp(reference_.nominalMidpointX() - heading_com_x, -0.035, 0.035) : 0.0;
        const double gain = -std::expm1(-kPolicyPeriod / 0.16);
        const double max_step = kPolicyPeriod * 0.12;
        double next_offset = posture_offset_m_ +
            std::clamp((desired - posture_offset_m_) * gain, -max_step, max_step);
        if (!moving && std::abs(next_offset) < 1.0e-5) next_offset = 0.0;
        const double velocity = (next_offset - posture_offset_m_) / kPolicyPeriod;
        posture_offset_m_ = next_offset;
        for (std::size_t leg = 0; leg < preview_contacts_.size(); ++leg) {
            result[2 + 3 * leg] -= static_cast<float>(posture_offset_m_);
            result[14 + 3 * leg] -= static_cast<float>(velocity);
        }
    }

    static constexpr double kPolicyPeriod = 0.020;
    static constexpr std::int64_t kPolicyPeriodNs = 20'000'000;
    static constexpr double kNominalXOffset = -0.01;  // Training removes the legacy forward offset.
    // The deployed PPO V1 sends the rate-limited command directly to the planner.
    // The training reference uses a 0.18 s low-pass instead.
    LocalGaitReference reference_{kNominalXOffset, true};
    std::array<int, 4> preview_contacts_{1, 1, 1, 1};
    std::array<bool, 4> corrective_swing_{};
    bool was_moving_ = false;
    int recovery_steps_left_ = 0;
    std::int64_t recovery_deadline_ns_ = 0;
    Eigen::Vector3d last_motion_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d recovery_command_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d policy_command_ = Eigen::Vector3d::Zero();
    double posture_offset_m_ = 0.0;

};

}  // namespace sysu219_guide_controller
