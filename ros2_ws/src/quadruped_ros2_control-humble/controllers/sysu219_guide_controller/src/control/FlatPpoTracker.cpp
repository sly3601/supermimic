#include "sysu219_guide_controller/control/FlatPpoTracker.h"

#include "controller_common/CtrlInterfaces.h"
#include "sysu219_guide_controller/control/LocalGaitReference.h"
#include "sysu219_guide_controller/gait/WaveGenerator.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "sysu219_guide_controller/control/StandardTrotReference.h"
#include "sysu219_guide_controller/robot/FloatingBaseModel.h"
#include <Eigen/Geometry>
#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <optional>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
constexpr double kPeriod = 0.02;
constexpr double kControllerPeriod = 0.004;
constexpr std::int64_t kPolicyPeriodNs = 20'000'000, kControllerPeriodNs = 4'000'000;
static_assert(kPolicyPeriodNs == 5 * FlatPpoTracker::kFlatV1ControlNs);
constexpr double kSecondsPerNanosecond = 1.0e-9;
constexpr double kTargetTimeConstant = 0.010;
constexpr double kHybridOdometryTimeConstant = 1.0;
const float kHybridOdometryAlpha = static_cast<float>(-std::expm1(-kPeriod / kHybridOdometryTimeConstant));
constexpr float kHybridVelocityOnlyAlpha = 0.6726238018f;  // 10 Hz digital cutoff at 50 Hz.
constexpr std::array<const char*, 4> kLegs{"FL", "FR", "RL", "RR"};  // Isaac articulation order
constexpr std::array<const char*, 3> kKinds{"hip", "thigh", "calf"};
constexpr std::array<double, 3> kPose{0., 0.67, -1.30}, kKp{285., 265., 265.};
constexpr std::array<double, 12> kFixedstandPose{
    0., 0., 0., 0.,
    0.90, 0.90, 0.90, 0.90,
    -1.53, -1.53, -1.30, -1.30,
};
constexpr std::array<double, 12> kLevelFixedstandPose{
    0., 0., 0., 0.,
    0.899420240848, 0.899420240848, 0.992370954531, 0.992370954531,
    -1.453994486517, -1.453994486517, -1.380859671511, -1.380859671511,
};
// Index of each FR/FL/RR/RL leg in the actor's FL/FR/RL/RR ordering.
constexpr std::array<std::size_t, 4> kTrimLegToActor{1, 0, 3, 2};
std::array<double, 2> ppoEffortBounds(double speed) {
    return {std::clamp(200. * (-1. - speed / 22.), -100., 0.),
            std::clamp(200. * ( 1. - speed / 22.), 0., 100.)};
}
constexpr double kRadiansPerDegree = 0.017453292519943295;
constexpr double kTwoPi = 360.0 * kRadiansPerDegree;
constexpr double kFixedstandStandingSpeed = 0.035;
constexpr double kFixedstandStandingYawRate = 3.0 * kRadiansPerDegree;
constexpr double kFixedstandStandingPitch = -2.0 * kRadiansPerDegree;
constexpr double kFixedstandPitchSlew = 0.9 * kRadiansPerDegree;
constexpr std::array<double, 3> kLow{-0.863, -2.1, -2.818}, kHigh{0.863, 4.501, -0.888};
constexpr std::array<double, 3> kCommandLimit{0.5, 0.05, 0.5};
// Intersection of the actor, URDF and downstream leg PD controller limits.
constexpr std::array<double, 3> kGaitLow{-0.638, -0.623, -2.322}, kGaitHigh{0.748, 1.65, -0.888};
constexpr char kGaitContract[] = "3ab3ec864488a0d2fdab999b7ccaba431696e8c27b87a751f1a7de1ad4d0fb45";
constexpr char kSmoothGaitContract[] = "98238c0bf8f22c9f2f9551f4a1c56e0f3881c6c56eb66bc504bbdb0fe08951d3";
constexpr char kLocalGaitContract[] = "f099e8b4e74eaf6f0b0c2df1aeae13329ef02cab8a75904f5a619583f36bb38c";
constexpr char kHybridGaitContract[] = "ef3bfbb7be7b1350eca8b7ef3211e9070947c6635f78384e936877da3fce1825";
constexpr char kDiagonalHybridGaitContract[] = "3320576f27f15e63d83b01b13b0f743e3f9c46b4e626a0e8adff40fc345c6d48";
constexpr char kSuperMimicContractId[] = "sysu219.supermimic_go2_key9_history10.v1";
constexpr char kSuperMimicContract[] = "012512b8855a6d1b3b7bee6edb141c32fdcfab6d0a7e8f3f89ba594157f25ba2";
constexpr char kSuperMimicHeadingContractId[] = "sysu219.supermimic_go2_key9_heading_feedback.v1";
constexpr char kSuperMimicHeadingContract[] = "28992f80051e9ea906aa2cc6a14e52c68be090561685f31ae33b04bd81dd51f0";
constexpr char kFlatV1ContractId[] = "sysu219.supermimic_flat76_history10.v1";
constexpr char kFlatV1Contract[] = "01a184396f9455c30fb39b2ae5cc4a1ee6a4fd92afd5f543e49aeb35e4c29ea3";
constexpr std::array kSuperMimicSlots{
    std::pair{"pure_hybrid_gait_key3.onnx", "3"},
    std::pair{"pure_hybrid_gait_key4.onnx", "4"},
    std::pair{"pure_hybrid_gait_key5.onnx", "5"},
};
constexpr char kHybridVelocityGaitId[] = "sysu219.pure_hybrid_gait77.v1";
constexpr char kHybridVelocityGaitContract[] = "9f517ad3d0bf8e566e2d365d17c1a3a455db3c4c644ad8711d7eedbb0403c055";
constexpr char kDiagonalHybridVelocityGaitContract[] = "4e59ccf367ca6e9de22f18127448059f482187b8da137e26ea765398bc2b61bc";
constexpr char kHybridVelocityOnlyId[] = "sysu219.pure_hybrid_gait74.velocity_odom.v1";
constexpr char kHybridVelocityOnlyContract[] = "52c68f5e7fba8c69ff1140794f2bac13e23cdca91c81ff0f112e4dbf4e0e644d";
constexpr char kHybridFixedstandPitchId[] = "sysu219.pure_hybrid_gait75.fixedstand_pitch.v1";
constexpr char kHybridFixedstandPitchContract[] = "cd690d6f22412a2d663720b7517318be589660969053c731376e9937ee147644";
constexpr char kHybridFixedstandCycleMotionId[] = "sysu219.pure_hybrid_gait79.fixedstand_cycle_motion.v1";
constexpr char kHybridFixedstandCycleMotionContract[] = "547b5f81139309b4cfc94fa788ff49d42ffbc384c6ca3b01436da2bb5d60c71d";
constexpr char kHybridFilteredOdometryId[] = "sysu219.pure_hybrid_gait75.filtered_odom.v1";
constexpr char kHybridFilteredOdometryContract[] = "40935967948bccd657c3cbdee7e6d9980e0d7d62d90ebadcdf581ac8dafce298";
constexpr char kHybridXYHoldId[] = "sysu219.pure_hybrid_gait75.xy_hold.v1";
constexpr char kHybridXYHoldContract[] = "e232761e259c78810a7a200f6783ba9d718c9f5fd6661cb222c9270e57cbe8aa";
constexpr char kHybridXYHoldObservationTrialContract[] = "c44dc19c28718d283f2919867f77c85bd0fb8635c662d3ab4730513940ce8dca";
constexpr char kKey9Checkpoint[] = "5b5db66f4034be1412bea800a45af0e18703aaf7c778d4b9ecb2481f1a1d0b73";
constexpr char kFlatCheckpoint[] = "5d16c702b3bba579830968f16c85722dbb06d75e7f1b6efd922fef3010363228";
constexpr char kFlatContract[] = "e0f63c48ba5536a61af412bffd122f650b3a18fed27b0f3210f9465d61c8d4ba";
constexpr char kTrackingContract[] = "930d512bfd01635766017ffa1368a462b5c42879b034827256b82d815737dd65";
constexpr std::size_t kProprioceptionWidth = 45;  // All feedback and past actions except base linear velocity.
constexpr std::size_t kLocalGaitWidth = kProprioceptionWidth + 26;
constexpr std::size_t kHybridPositionWidth = kLocalGaitWidth + 3;
constexpr std::size_t kSuperMimicHistoryLength = 10;
constexpr std::size_t kSuperMimicInputWidth = kHybridPositionWidth * kSuperMimicHistoryLength;
constexpr std::size_t kSuperMimicHeadingInputWidth = kSuperMimicInputWidth + 1;
constexpr std::size_t kHybridVelocityOnlyWidth = kLocalGaitWidth + 3;
constexpr std::size_t kHybridFixedstandPitchWidth = kHybridVelocityOnlyWidth + 1;
constexpr std::size_t kFlatV1FrameWidth = kHybridFixedstandPitchWidth + 1;
constexpr std::size_t kFlatV1InputWidth = kFlatV1FrameWidth * kSuperMimicHistoryLength;
static_assert(kFlatV1InputWidth == 760 && kFlatV1InputWidth >= kSuperMimicHeadingInputWidth);
constexpr std::size_t kHybridFixedstandCycleMotionWidth = kHybridFixedstandPitchWidth + 4;
constexpr std::size_t kHybridVelocityWidth = kHybridPositionWidth + 3;
constexpr std::size_t kHybridFilteredOdometryWidth = kLocalGaitWidth + 4;

struct PolicySpec {
    const char* model;
    const char* id;
    const char* fingerprint;
    int64_t width;
    bool pure;
    bool filtered_targets;
};

PolicySpec policyFor(FlatPpoTracker::Mode mode) {
    using Mode = FlatPpoTracker::Mode;
    switch (mode) {
        case Mode::FlatMpc:
            return {"mpc_flat_ppo.onnx", "sysu219.flat48.v1", kFlatContract, 48, false, false};
        case Mode::FootTrackingMpc:
            return {"mpc_foot_tracker.onnx", "sysu219.mpc_foot64.v1", kTrackingContract, 64, false, false};
        case Mode::PureGait:
            return {"pure_gait_ppo.onnx", "sysu219.pure_gait50.v2", kGaitContract, 50, true, false};
        case Mode::SmoothGait:
            return {"pure_smooth_gait_ppo.onnx", "sysu219.pure_gait74.v1", kSmoothGaitContract, 74, true, true};
        case Mode::LocalGait:
            return {"pure_local_gait_ppo.onnx", "sysu219.pure_local_gait71.v1", kLocalGaitContract, 71, true, true};
        case Mode::HybridGait:
            return {"pure_hybrid_gait_ppo.onnx", "sysu219.pure_hybrid_gait74.v1",
                    kHybridGaitContract, kHybridPositionWidth, true, true};
    }
    throw std::invalid_argument("Unknown PPO deployment mode");
}

template<class Interfaces>
auto port(Interfaces& interfaces, const std::string& joint, const char* field) {
    const std::string suffix = joint + "/" + field;
    using Pointer = decltype(&interfaces.front().get());
    Pointer found = nullptr;
    for (const auto& entry : interfaces) {
        const auto name = entry.get().get_name();
        if (name == suffix || (name.size() > suffix.size() &&
            name.compare(name.size() - suffix.size() - 1, suffix.size() + 1, "/" + suffix) == 0)) {
            if (found) throw std::runtime_error("Ambiguous ROS interface " + suffix);
            found = &entry.get();
        }
    }
    if (!found) throw std::runtime_error("Missing ROS interface " + suffix);
    return found;
}

void checkTensor(const Ort::TypeInfo& type, int64_t width) {
    if (type.GetONNXType() != ONNX_TYPE_TENSOR) throw std::runtime_error("Actor expects tensor I/O");
    const auto info = type.GetTensorTypeAndShapeInfo();
    if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        info.GetShape() != std::vector<int64_t>{1, width}) throw std::runtime_error("Actor tensor shape/type mismatch");
}

std::string metadata(const Ort::ModelMetadata& meta, const char* key) {
    Ort::AllocatorWithDefaultOptions alloc;
    const auto value = meta.LookupCustomMetadataMapAllocated(key, alloc);
    return value ? value.get() : "";
}

double checked(double value) {
    if (!std::isfinite(value)) throw std::runtime_error("Nonfinite PPO feedback, reference, or actor value");
    return value;
}

class PlanarOdometryHold {
public:
    using Sample = std::array<float, 4>;  // x, y, vx, vy in the fixed entry-heading frame.

    struct ForwardParameters {
        float kp;
        float kd;
        float positionDeadband;
        float trimLimit;
        float positionCutoffHz;
        float velocityCutoffHz;
        float trimSlew;
    };

    void configureForward(ForwardParameters parameters) {
        const auto [kp, kd, positionDeadband, trimLimit, positionCutoffHz, velocityCutoffHz, trimSlew] = parameters;
        constexpr double nyquistHz = 0.5 / kPeriod;
        if (!std::isfinite(kp) || kp < 0.f || !std::isfinite(kd) || kd < 0.f ||
            !std::isfinite(positionDeadband) || positionDeadband < 0.f ||
            !std::isfinite(trimLimit) || trimLimit < 0.f || trimLimit > 0.3f ||
            !std::isfinite(positionCutoffHz) || positionCutoffHz <= 0.f || positionCutoffHz >= nyquistHz ||
            !std::isfinite(velocityCutoffHz) || velocityCutoffHz <= 0.f || velocityCutoffHz >= nyquistHz ||
            !std::isfinite(trimSlew) || trimSlew <= 0.f)
            throw std::runtime_error("Invalid PPO forward hold parameters");
        const auto lowPassAlpha = [](double cutoffHz) {
            constexpr double pi = 3.14159265358979323846;
            const double sine = std::sin(pi * cutoffHz * kPeriod);
            // Set the digital one-pole filter's -3 dB frequency at 50 Hz sampling.
            return static_cast<float>(2.0 * sine / (std::sqrt(1.0 + sine * sine) + sine));
        };
        forwardPositionAlpha_ = lowPassAlpha(positionCutoffHz);
        forwardVelocityAlpha_ = lowPassAlpha(velocityCutoffHz);
        forwardMaxTrimStep_ = static_cast<float>(trimSlew * kPeriod);
        forward_ = parameters;
    }

    bool usesForwardHold() const { return forward_.has_value(); }

    void configureLateral(float positionGain, float positionDeadband, float trimLimit) {
        positionGain_[1] = positionGain;
        positionDeadband_[1] = positionDeadband;
        trimLimit_[1] = trimLimit;
    }

    void reset() {
        seedPending_ = true;
        active_ = false;
        nextSample_ = 0;
        entryTrim_.fill(0.f);
    }

    Eigen::Vector2d advance(const Sample& motion, bool active, double relativeYaw) {
        if (seedPending_) {
            previous_ = older_ = filtered_ = motion;
            if (!forward_) window_.fill(motion);
            seedPending_ = false;
        }
        Sample median{};
        for (std::size_t axis = 0; axis < motion.size(); ++axis) {
            median[axis] = std::clamp(motion[axis], std::min(previous_[axis], older_[axis]),
                                     std::max(previous_[axis], older_[axis]));
        }
        if (forward_) {
            for (std::size_t axis = 0; axis < motion.size(); ++axis) {
                const float alpha = axis < 2 ? forwardPositionAlpha_ : forwardVelocityAlpha_;
                filtered_[axis] += alpha * (median[axis] - filtered_[axis]);
            }
        } else {
            window_[nextSample_] = median;
            nextSample_ = (nextSample_ + 1) % window_.size();
            for (std::size_t axis = 0; axis < motion.size(); ++axis) {
                float sum = 0.f;
                for (const auto& value : window_) sum += value[axis];
                // At 50 Hz a 0.65-s gait period spans 32.5 samples.
                const float mean = (sum - 0.5f * window_[nextSample_][axis]) / 32.5f;
                filtered_[axis] += kFilterAlpha * (mean - filtered_[axis]);
            }
        }
        older_ = previous_;
        previous_ = motion;

        const auto c = static_cast<float>(std::cos(relativeYaw));
        const auto s = static_cast<float>(std::sin(relativeYaw));
        if (active && !active_) {
            anchor_ = {filtered_[0], filtered_[1]};
            if (forward_) forwardAxis_ = {c, s};
        }
        active_ = active;
        if (forward_) {
            float desired = 0.f;
            if (active) {
                const auto& hold = *forward_;
                const float positionError = forwardAxis_[0] * (anchor_[0] - filtered_[0]) +
                                            forwardAxis_[1] * (anchor_[1] - filtered_[1]);
                const float measuredSpeed = forwardAxis_[0] * filtered_[2] + forwardAxis_[1] * filtered_[3];
                const float alignment = c * forwardAxis_[0] + s * forwardAxis_[1];
                const float correction = hold.kp * deadband(positionError, hold.positionDeadband) -
                                         hold.kd * measuredSpeed;
                desired = std::clamp(alignment * correction, -hold.trimLimit, hold.trimLimit);
            }
            entryTrim_[0] += std::clamp(desired - entryTrim_[0], -forwardMaxTrimStep_, forwardMaxTrimStep_);
            return {entryTrim_[0], 0.0};
        }
        for (std::size_t axis = 0; axis < entryTrim_.size(); ++axis) {
            float desired = 0.f;
            if (active) {
                const float positionError = deadband(anchor_[axis] - filtered_[axis], positionDeadband_[axis]);
                const float speedError = deadband(filtered_[axis + 2], 0.008f);
                desired = std::clamp(positionGain_[axis] * positionError - 0.6f * speedError,
                                     -trimLimit_[axis], trimLimit_[axis]);
            }
            entryTrim_[axis] += std::clamp(desired - entryTrim_[axis], -kMaxTrimStep, kMaxTrimStep);
        }
        const float bodyX = c * entryTrim_[0] + s * entryTrim_[1];
        const float bodyY = -s * entryTrim_[0] + c * entryTrim_[1];
        return {bodyX, std::clamp(bodyY, -trimLimit_[1], trimLimit_[1])};
    }

private:
    static float deadband(float value, float threshold) {
        return std::copysign(std::max(0.f, std::abs(value) - threshold), value);
    }

    inline static const float kFilterAlpha = static_cast<float>(-std::expm1(-kPeriod / 0.25));
    static constexpr float kMaxTrimStep = static_cast<float>(0.025 * kPeriod);
    std::array<float, 2> positionGain_{0.35f, 0.35f};
    std::array<float, 2> positionDeadband_{0.015f, 0.015f};
    std::array<float, 2> trimLimit_{0.05f, 0.04f};
    std::optional<ForwardParameters> forward_;
    float forwardPositionAlpha_ = 0.f;
    float forwardVelocityAlpha_ = 0.f;
    float forwardMaxTrimStep_ = 0.f;
    std::array<float, 2> forwardAxis_{1.f, 0.f};

    Sample previous_{}, older_{}, filtered_{};
    std::array<Sample, 33> window_{};
    std::array<float, 2> anchor_{}, entryTrim_{};
    std::size_t nextSample_ = 0;
    bool seedPending_ = true;
    bool active_ = false;
};

bool isFixedstandStandingCommand(const Eigen::Vector3d& command) {
    return command.head<2>().cwiseAbs().maxCoeff() <= kFixedstandStandingSpeed &&
           std::abs(command.z()) <= kFixedstandStandingYawRate;
}

class StandingCycleMotion {
public:
    void reset() {
        next_ = count_ = 0;
        standing_since_ns_ = -1;
        heading_active_ = false;
        command_path_.setZero();
        cycle_rate_seeded_ = false;
    }

    std::array<float, 4> update(const Eigen::Vector2d& position, double yaw, const Eigen::Vector3d& command,
                                std::int64_t elapsed_ns, std::int64_t period_ns) {
        const bool standing = count_ != 0 && isFixedstandStandingCommand(command);
        const bool entering_standing = standing && standing_since_ns_ < 0;
        if (entering_standing) standing_since_ns_ = elapsed_ns;
        if (!standing) standing_since_ns_ = -1;

        std::array<float, 4> observation{};
        const bool heading_hold = standing && command.z() == 0.;
        if (heading_hold && !heading_active_) heading_reference_ = yaw;
        if (heading_hold) observation[0] = static_cast<float>(std::remainder(heading_reference_ - yaw, kTwoPi));
        heading_active_ = heading_hold;

        const auto capacity = history_.size();
        if (count_ == 0) {
            unwrapped_yaw_ = yaw;
        } else {
            const double yaw_change = std::remainder(yaw - previous_yaw_, kTwoPi);
            unwrapped_yaw_ += yaw_change;
            const double midpoint_yaw = entering_standing ? yaw : yaw - 0.5 * yaw_change;
            const std::int64_t previous_ns = history_[(next_ + capacity - 1) % capacity].elapsed_ns;
            const double dt = static_cast<double>(elapsed_ns - previous_ns) * kSecondsPerNanosecond;
            // The previous policy command was held during the interval that just ended.
            const double c = std::cos(midpoint_yaw), s = std::sin(midpoint_yaw);
            const Eigen::Vector3d world_command(c * previous_command_.x() - s * previous_command_.y(),
                                               s * previous_command_.x() + c * previous_command_.y(),
                                               previous_command_.z());
            command_path_ += dt * world_command;
        }
        previous_yaw_ = yaw;
        previous_command_ = command;
        // InEKF projects the deployed pose to the current control stamp.
        const Eigen::Vector3d residual = Eigen::Vector3d(position.x(), position.y(), unwrapped_yaw_) - command_path_;

        bool cycle_ready = false;
        if (standing && elapsed_ns - standing_since_ns_ >= period_ns) {
            const std::int64_t target_ns = elapsed_ns - period_ns;
            const auto oldest = (next_ + capacity - count_) % capacity;
            for (std::size_t i = 1; i < count_; ++i) {
                const auto& before = history_[(oldest + i - 1) % capacity];
                const auto& after = history_[(oldest + i) % capacity];
                if (target_ns < before.elapsed_ns || target_ns > after.elapsed_ns) continue;
                const double fraction = static_cast<double>(target_ns - before.elapsed_ns) /
                                        static_cast<double>(after.elapsed_ns - before.elapsed_ns);
                const Eigen::Vector3d previous = before.residual + fraction * (after.residual - before.residual);
                const Eigen::Vector3d rate = (residual - previous) /
                                             (static_cast<double>(period_ns) * kSecondsPerNanosecond);
                const double c = std::cos(yaw), s = std::sin(yaw);
                const Eigen::Vector3d heading_rate(c * rate.x() + s * rate.y(),
                                                  -s * rate.x() + c * rate.y(), rate.z());
                if (cycle_rate_seeded_) {
                    const double alpha = kHybridVelocityOnlyAlpha;
                    filtered_cycle_rate_ += alpha * (heading_rate - filtered_cycle_rate_);
                } else {
                    filtered_cycle_rate_ = heading_rate;
                    cycle_rate_seeded_ = true;
                }
                observation[1] = static_cast<float>(filtered_cycle_rate_.x());
                observation[2] = static_cast<float>(filtered_cycle_rate_.y());
                observation[3] = static_cast<float>(filtered_cycle_rate_.z());
                cycle_ready = true;
                break;
            }
        }
        // Keep the trained inactive value and do not carry filter state across standing intervals.
        if (!cycle_ready) cycle_rate_seeded_ = false;
        history_[next_] = {elapsed_ns, residual};
        next_ = (next_ + 1) % capacity;
        count_ = std::min(count_ + 1, capacity);
        return observation;
    }

private:
    struct Sample {
        std::int64_t elapsed_ns;
        Eigen::Vector3d residual;
    };
    std::array<Sample, 36> history_{};  // 0.650 s at 50 Hz plus interpolation endpoints.
    std::size_t next_ = 0, count_ = 0;
    std::int64_t standing_since_ns_ = -1;
    Eigen::Vector3d previous_command_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d command_path_ = Eigen::Vector3d::Zero();
    double previous_yaw_ = 0., unwrapped_yaw_ = 0., heading_reference_ = 0.;
    bool heading_active_ = false;
    bool cycle_rate_seeded_ = false;
    Eigen::Vector3d filtered_cycle_rate_ = Eigen::Vector3d::Zero();
};
}

struct FlatPpoTracker::Impl {
    struct Joint {
        hardware_interface::LoanedStateInterface *q, *dq;
        hardware_interface::LoanedCommandInterface *pos, *vel, *effort, *kp, *kd;
    };
    struct HybridMeasurement {
        const Eigen::Vector3d& position;
        const Eigen::Vector3d& velocity;
        double yaw;
        std::int64_t elapsed_ns;       // Shared gait phase, counted in controller ticks for V1.
        std::int64_t host_elapsed_ns;  // Actual time since entry, for the filter and watchdog.
        const WaveGenerator& wave;
        sysu219::wbc::FloatingBaseModel* geometry;
    };
    CtrlInterfaces& io;
    const Mode mode;
    PolicySpec policy;
    std::array<Joint, 12> joints{};
    std::array<hardware_interface::LoanedStateInterface*, 7> imu{};
    std::array<double, 12> nominalPose{};
    std::array<double, 12> startPos{}, startKp{}, startKd{}, goal{};
    std::array<double, 12> firstPole{}, smoothedPos{};
    SmoothGaitReference smoothReference;
    LocalGaitReference localReference;
    std::array<float, kHybridFixedstandCycleMotionWidth> obs{};
    std::array<float, kFlatV1InputWidth> actorInput{};
    std::array<float, 12> raw{};
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "sysu219_mpc_ppo"};
    Ort::MemoryInfo memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::unique_ptr<Ort::Session> session;
    Ort::Value input{nullptr}, output{nullptr};
    bool started = false, fault = false, inferred = false;
    bool supermimic = false;
    bool flat_v1 = false;
    bool walk_heading_latched = false;
    double walk_heading = 0.;
    sysu219_guide_controller::StandardTrotReference standardTrotReference;
    bool supermimic_heading_feedback = false;
    bool superMimicWasTurning = false, superMimicWasMoving = false;
    double superMimicHeadingAnchor = 0.;
    bool equal_hybrid_phases = false, hybrid_velocity = false, hybrid_filtered_odometry = false;
    bool hybrid_xy_hold = false, hybrid_velocity_only = false, hybrid_fixedstand_pitch = false;
    bool hybrid_fixedstand_cycle_motion = false;
    bool use_standing_cycle_feedback = false;
    double elapsed = 0., sinceInference = 0., blend = 0.;
    double sinceHostTick = 0.;
    std::int64_t nextHybridPolicyNs = 0, previousHybridPolicyNs = 0;
    std::int64_t nextHybridHostNs = 0, previousHybridHostNs = 0;
    Eigen::Vector3d hybridPositionOrigin = Eigen::Vector3d::Zero();
    Eigen::Vector2d hybridHeading = Eigen::Vector2d::UnitX();
    double hybridEntryYaw = 0.;
    std::array<float, 4> hybridOdometryFirstPole{}, hybridOdometrySecondPole{};
    std::array<float, 3> hybridFilteredVelocity{};
    double fixedstandPitchTarget = 0.;
    StandingCycleMotion standingCycleMotion;
    PlanarOdometryHold planarHold;
    double transition, entryTolerance, entrySpeed, maxDt;

    Impl(CtrlInterfaces& interfaces, Mode selected, const std::filesystem::path& path)
        : io(interfaces), mode(selected), policy(policyFor(mode)) {
        if (!io.node) throw std::runtime_error("Missing ROS controller node");
        transition = checked(io.node->get_parameter("rl_pose_transition_s").as_double());
        entryTolerance = checked(io.node->get_parameter("rl_entry_tolerance_rad").as_double());
        entrySpeed = checked(io.node->get_parameter("rl_entry_velocity_rad_s").as_double());
        maxDt = checked(io.node->get_parameter("rl_max_control_period_s").as_double());
        if (transition <= 0. || entryTolerance <= 0. || entrySpeed <= 0. || maxDt < kPeriod)
            throw std::runtime_error("Invalid standing transition or timer settings");
        if (policy.pure && std::abs(transition - 0.5) > 1.e-9)
            throw std::runtime_error("Pure PPO was trained with a 0.5-s standing transition");
        for (std::size_t j = 0; j < joints.size(); ++j) {
            const std::string name = std::string(kLegs[j % 4]) + "_" + kKinds[j / 4] + "_joint";
            joints[j] = {port(io.joint_position_state_interface_, name, "position"),
                         port(io.joint_velocity_state_interface_, name, "velocity"),
                         port(io.joint_position_command_interface_, name, "position"),
                         port(io.joint_velocity_command_interface_, name, "velocity"),
                         port(io.joint_torque_command_interface_, name, "effort"),
                         port(io.joint_kp_command_interface_, name, "kp"),
                         port(io.joint_kd_command_interface_, name, "kd")};
        }
        const std::array<const char*, 7> fields{"orientation.w", "orientation.x", "orientation.y", "orientation.z",
                                                "angular_velocity.x", "angular_velocity.y", "angular_velocity.z"};
        const auto name = io.node->get_parameter("imu_name").as_string();
        for (std::size_t i = 0; i < fields.size(); ++i) imu[i] = port(io.imu_state_interface_, name, fields[i]);
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(1);
        options.SetInterOpNumThreads(1);
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_DISABLE_ALL);
        session = std::make_unique<Ort::Session>(env, path.c_str(), options);
        if (session->GetInputCount() != 1 || session->GetOutputCount() != 1)
            throw std::runtime_error("Actor must have a single input and output");
        checkTensor(session->GetOutputTypeInfo(0), 12);
        Ort::AllocatorWithDefaultOptions allocator;
        if (std::string(session->GetInputNameAllocated(0, allocator).get()) != "obs" ||
            std::string(session->GetOutputNameAllocated(0, allocator).get()) != "actions")
            throw std::runtime_error("Wrong actor tensor names");
        const auto meta = session->GetModelMetadata();
        const auto sha = metadata(meta, "sysu219.checkpoint_sha256");
        const auto fingerprint = metadata(meta, "sysu219.contract_sha256");
        const auto contract = metadata(meta, "sysu219.contract_id");
        const auto modelName = path.filename().string();
        const auto slot = std::find_if(kSuperMimicSlots.begin(), kSuperMimicSlots.end(),
                                       [&modelName](const auto& entry) { return modelName == entry.first; });
        const bool isSuperMimicSlot = slot != kSuperMimicSlots.end();
        supermimic_heading_feedback = mode == Mode::HybridGait && contract == kSuperMimicHeadingContractId;
        flat_v1 = mode == Mode::HybridGait && contract == kFlatV1ContractId;
        supermimic = mode == Mode::HybridGait &&
            (contract == kSuperMimicContractId || supermimic_heading_feedback || flat_v1);
        if (flat_v1 != (modelName == "pure_hybrid_gait_key5.onnx") ||
            supermimic_heading_feedback || supermimic != isSuperMimicSlot ||
            (isSuperMimicSlot && metadata(meta, "sysu219.keyboard_slot") != slot->second))
            throw std::runtime_error("SYSU219 SuperMimic policy does not match its keyboard slot");
        hybrid_velocity = mode == Mode::HybridGait && contract == kHybridVelocityGaitId;
        hybrid_fixedstand_cycle_motion = mode == Mode::HybridGait && contract == kHybridFixedstandCycleMotionId;
        hybrid_fixedstand_pitch = hybrid_fixedstand_cycle_motion ||
            (mode == Mode::HybridGait && contract == kHybridFixedstandPitchId);
        hybrid_velocity_only = flat_v1 || hybrid_fixedstand_pitch || (mode == Mode::HybridGait && contract == kHybridVelocityOnlyId);
        hybrid_xy_hold = mode == Mode::HybridGait && contract == kHybridXYHoldId;
        hybrid_filtered_odometry = hybrid_xy_hold || (mode == Mode::HybridGait && contract == kHybridFilteredOdometryId);
        const bool lateralObservationTrial = hybrid_xy_hold && fingerprint == kHybridXYHoldObservationTrialContract;
        if (flat_v1) {
            policy.id = kFlatV1ContractId;
            policy.fingerprint = kFlatV1Contract;
            policy.width = kFlatV1FrameWidth;
        } else if (hybrid_filtered_odometry) {
            policy.id = hybrid_xy_hold ? kHybridXYHoldId : kHybridFilteredOdometryId;
            policy.fingerprint = hybrid_xy_hold ? kHybridXYHoldContract : kHybridFilteredOdometryContract;
            if (lateralObservationTrial) policy.fingerprint = kHybridXYHoldObservationTrialContract;
            policy.width = kHybridFilteredOdometryWidth;
        } else if (hybrid_fixedstand_cycle_motion) {
            policy.id = kHybridFixedstandCycleMotionId;
            policy.fingerprint = kHybridFixedstandCycleMotionContract;
            policy.width = kHybridFixedstandCycleMotionWidth;
        } else if (hybrid_velocity_only) {
            policy.id = hybrid_fixedstand_pitch ? kHybridFixedstandPitchId : kHybridVelocityOnlyId;
            policy.fingerprint = hybrid_fixedstand_pitch ? kHybridFixedstandPitchContract : kHybridVelocityOnlyContract;
            policy.width = kHybridVelocityOnlyWidth + (hybrid_fixedstand_pitch ? 1 : 0);
        } else if (hybrid_velocity) {
            policy.id = kHybridVelocityGaitId;
            policy.fingerprint = kHybridVelocityGaitContract;
            policy.width = kHybridVelocityWidth;
        } else if (supermimic) {
            policy.id = supermimic_heading_feedback ? kSuperMimicHeadingContractId : kSuperMimicContractId;
            policy.fingerprint = supermimic_heading_feedback ? kSuperMimicHeadingContract : kSuperMimicContract;
            policy.width = kHybridPositionWidth;
        }
        const auto diagonal_fingerprint = (hybrid_filtered_odometry || hybrid_velocity_only || supermimic)
            ? policy.fingerprint : hybrid_velocity ? kDiagonalHybridVelocityGaitContract : kDiagonalHybridGaitContract;
        equal_hybrid_phases = mode == Mode::HybridGait && fingerprint == diagonal_fingerprint;
        if (contract != policy.id ||
            (fingerprint != policy.fingerprint && !equal_hybrid_phases) ||
            sha.size() != 64 || sha.find_first_not_of("0123456789abcdef") != std::string::npos ||
            (mode == Mode::FlatMpc && sha != kFlatCheckpoint))
            throw std::runtime_error("Wrong SYSU219 deployment contract or checkpoint");
        for (std::size_t j = 0; j < nominalPose.size(); ++j)
            nominalPose[j] = hybrid_fixedstand_pitch ? kFixedstandPose[j] : kPose[j / 4];
        if (flat_v1) nominalPose = kLevelFixedstandPose;
        use_standing_cycle_feedback = hybrid_fixedstand_cycle_motion && modelName == "pure_hybrid_gait_key4.onnx";
        const bool key9ForwardHold = equal_hybrid_phases && sha == kKey9Checkpoint &&
                                     modelName == "pure_hybrid_gait_key9.onnx";
        if (lateralObservationTrial) {
            planarHold.configureLateral(0.50f, 0.015f, 0.06f);
        } else if (hybrid_xy_hold && modelName == "pure_hybrid_gait_key6.onnx") {
            planarHold.configureLateral(2.50f, 0.01f, 0.06f);
        } else if (key9ForwardHold) {
            const PlanarOdometryHold::ForwardParameters hold{
                static_cast<float>(io.node->get_parameter("rl_key9_hold_kp").as_double()),
                static_cast<float>(io.node->get_parameter("rl_key9_hold_kd").as_double()),
                static_cast<float>(io.node->get_parameter("rl_key9_hold_position_deadband_m").as_double()),
                static_cast<float>(io.node->get_parameter("rl_key9_hold_max_trim_m_s").as_double()),
                static_cast<float>(io.node->get_parameter("rl_key9_hold_position_cutoff_hz").as_double()),
                static_cast<float>(io.node->get_parameter("rl_key9_hold_velocity_cutoff_hz").as_double()),
                static_cast<float>(io.node->get_parameter("rl_key9_hold_trim_slew_m_s2").as_double())};
            planarHold.configureForward(hold);
            RCLCPP_INFO(io.node->get_logger(),
                        "%s forward hold: Kp=%.3f Kd=%.3f deadband=%.3f m trim=%.3f m/s "
                        "pos_cutoff=%.1f Hz vel_cutoff=%.1f Hz slew=%.3f m/s^2",
                        modelName.c_str(), hold.kp, hold.kd, hold.positionDeadband, hold.trimLimit,
                        hold.positionCutoffHz, hold.velocityCutoffHz, hold.trimSlew);
        }
        // V1 includes yaw error in each frame. Only the legacy heading policy appends it once.
        int64_t inputWidth = policy.width;
        if (supermimic) {
            inputWidth *= kSuperMimicHistoryLength;
            if (supermimic_heading_feedback) ++inputWidth;
        }
        checkTensor(session->GetInputTypeInfo(0), inputWidth);
        const std::array<int64_t, 2> inShape{1, inputWidth}, outShape{1, 12};
        input = Ort::Value::CreateTensor<float>(memory, supermimic ? actorInput.data() : obs.data(),
                                                static_cast<std::size_t>(inputWidth), inShape.data(), 2);
        output = Ort::Value::CreateTensor<float>(memory, raw.data(), raw.size(), outShape.data(), 2);
        infer();  // Initialize the execution path before entering TROTTING.
        raw.fill(0.f);
        RCLCPP_INFO(io.node->get_logger(), "%s loaded %s, checkpoint %s",
                    supermimic_heading_feedback ? "SuperMimic with heading feedback" : supermimic ? "SuperMimic" : "PPO",
                    path.c_str(), sha.c_str());
    }

    void infer() {
        constexpr std::array<const char*, 1> inputs{"obs"}, outputs{"actions"};
        session->Run(Ort::RunOptions{nullptr}, inputs.data(), &input, 1, outputs.data(), &output, 1);
        for (float a : raw) {
            checked(a);
            if (supermimic && std::abs(a) > 3.0f)
                throw std::runtime_error("SuperMimic action outside the trained range");
        }
    }

    void captureActorHistory() {
        // Append only at 50 Hz. The exported actor reads the command from the newest frame.
        const auto width = static_cast<std::size_t>(policy.width);
        if (!started) {
            for (std::size_t frame = 0; frame < kSuperMimicHistoryLength; ++frame)
                std::copy_n(obs.data(), width, actorInput.data() + frame * width);
            return;
        }
        const auto retained = (kSuperMimicHistoryLength - 1) * width;
        std::memmove(actorInput.data(), actorInput.data() + width, retained * sizeof(float));
        std::copy_n(obs.data(), width, actorInput.data() + retained);
    }

    void captureActorHeading(double yaw, const Eigen::Vector3d& command) {
        const bool turning = command.z() != 0.;
        const bool moving = (command.array() != 0.).any();
        // The native Key9 anchor latches at entry, when a turn ends, or when motion stops.
        if (!started || (superMimicWasTurning && !turning) || (superMimicWasMoving && !moving))
            superMimicHeadingAnchor = yaw;
        superMimicWasTurning = turning;
        superMimicWasMoving = moving;
        actorInput[kSuperMimicInputWidth] = turning
            ? 0.f : static_cast<float>(std::remainder(superMimicHeadingAnchor - yaw, kTwoPi));
    }

    double lateralSpeedLimit() const {
        if (flat_v1) return kFlatV1SpeedLimit;
        if (hybrid_fixedstand_pitch) return kFixedstandStandingSpeed;
        return hybrid_xy_hold ? kHybridLateralSpeedLimit : 0.;
    }

    void update(double dt, const Eigen::Vector3d* velocity, const Eigen::Vector3d& cmd,
                const Eigen::Matrix<double, 3, 4>& feet, const Eigen::Matrix<int, 4, 1>& contact, double gaitCycle,
                const SmoothGaitReference::Measurement* measurement = nullptr,
                const HybridMeasurement* hybrid = nullptr) {
        if (!std::isfinite(dt) || dt < 0. || dt > maxDt) throw std::runtime_error("Invalid control interval");
        inferred = false;
        if (dt == 0.) return;
        const bool local = mode == Mode::LocalGait || mode == Mode::HybridGait;
        if (!cmd.allFinite() || (!local && (!velocity || !velocity->allFinite())))
            throw std::runtime_error("Invalid policy velocity input");
        const bool smooth = mode == Mode::SmoothGait;
        if (smooth) {
            if (!measurement || !measurement->position_w.allFinite() || !measurement->velocity_w.allFinite() ||
                !measurement->feet_w.allFinite() || !std::isfinite(measurement->yaw) ||
                !std::isfinite(measurement->yaw_rate_w))
                throw std::runtime_error("Invalid estimated state for smooth PPO");
        }
        const bool forwardHold = planarHold.usesForwardHold();
        if (mode == Mode::HybridGait && (!hybrid || (!hybrid_velocity_only && !hybrid->position.allFinite()) ||
                ((forwardHold || hybrid_fixedstand_cycle_motion) && !hybrid->position.head<2>().allFinite()) ||
                ((hybrid_velocity || hybrid_velocity_only) && !hybrid->velocity.allFinite()) ||
                (hybrid_filtered_odometry && !hybrid->velocity.head<2>().allFinite()) ||
                !std::isfinite(hybrid->yaw) || hybrid->elapsed_ns < 0 ||
                (!started && (hybrid->elapsed_ns != 0 || hybrid->host_elapsed_ns != 0)) ||
                (started && hybrid->host_elapsed_ns < previousHybridHostNs))) {
            throw std::runtime_error("Invalid hybrid odometry or shared gait time");
        }
        if (hybrid && !started) {
            const double period = flat_v1 ? WaveGenerator::kLevelDiagonalTrotPeriod
                : equal_hybrid_phases ? WaveGenerator::kDiagonalTrotPeriod
                                                      : WaveGenerator::kLegacyTrotPeriod;
            const double stance_ratio = flat_v1 ? WaveGenerator::kLevelDiagonalTrotStanceRatio
                : equal_hybrid_phases ? WaveGenerator::kDiagonalTrotStanceRatio
                                                            : WaveGenerator::kLegacyTrotStanceRatio;
            if (std::abs(hybrid->wave.getGaitPeriod() - period) > 1.e-12 ||
                std::abs(hybrid->wave.get_t_stance() - period * stance_ratio) > 1.e-12)
                throw std::runtime_error("Hybrid PPO clock disagrees with the deployed policy contract");
        }
        double hostInterval = kControllerPeriod;
        if (policy.filtered_targets) {
            if (hybrid && started) {
                // V1 gets exactly one filter update per guide callback. Keep
                // the measured interval and never replay a missed callback.
                const auto intervalNs = hybrid->host_elapsed_ns - previousHybridHostNs;
                if (flat_v1 && (intervalNs <= 0 || intervalNs > kPolicyPeriodNs))
                    throw std::runtime_error("Invalid flat V1 controller clock interval");
                if (!flat_v1 && hybrid->host_elapsed_ns < nextHybridHostNs) return;
                hostInterval = intervalNs * kSecondsPerNanosecond;
            } else if (started) {
                sinceHostTick += dt;
                if (sinceHostTick + 1.e-12 < kControllerPeriod) return;
                // A faster caller can hold the last command between host ticks.
                // A late callback never sends several corrections using one sample.
                sinceHostTick = std::max(0., sinceHostTick - kControllerPeriod *
                    std::floor((sinceHostTick + 1.e-12) / kControllerPeriod));
            }
        }
        const auto& lower = policy.pure ? kGaitLow : kLow;
        const auto& upper = policy.pure ? kGaitHigh : kHigh;
        std::array<double, 12> q{}, dq{};
        for (std::size_t j = 0; j < joints.size(); ++j) {
            q[j] = checked(joints[j].q->get_value());
            dq[j] = checked(joints[j].dq->get_value());
            if (!policy.pure && std::abs(dq[j]) > 22.) throw std::runtime_error("PPO joint speed outside motor envelope");
            if (!started) {
                startPos[j] = checked(joints[j].pos->get_value());
                startKp[j] = checked(joints[j].kp->get_value());
                startKd[j] = checked(joints[j].kd->get_value());
                if (startKp[j] < 0. || startKd[j] < 0. || std::abs(q[j] - startPos[j]) > entryTolerance ||
                    std::abs(dq[j]) > entrySpeed || startPos[j] < lower[j / 4] || startPos[j] > upper[j / 4])
                    throw std::runtime_error("PPO requires settled standing feedback at entry");
                if (policy.filtered_targets) {
                    if (q[j] < lower[j / 4] || q[j] > upper[j / 4])
                        throw std::runtime_error("PPO standing feedback is outside joint bounds");
                    startPos[j] = firstPole[j] = smoothedPos[j] = q[j];
                }
            }
        }
        Eigen::Quaterniond rot(checked(imu[0]->get_value()), checked(imu[1]->get_value()),
                               checked(imu[2]->get_value()), checked(imu[3]->get_value()));
        if (!std::isfinite(rot.norm()) || rot.norm() < 1.e-6) throw std::runtime_error("Invalid IMU orientation");
        const Eigen::Vector3d gravity = rot.normalized().conjugate() * Eigen::Vector3d(0., 0., -1.);
        const double lateralLimit = lateralSpeedLimit();
        const bool lateralCommand = hybrid && lateralLimit > 0.0 && cmd.y() != 0.0;
        Eigen::Vector3d bounded = FlatPpoTracker::boundCommand(cmd);
        if (flat_v1) {
            bounded = cmd;
            const double speed = std::hypot(cmd.x(), cmd.y());
            if (speed > kFlatV1SpeedLimit) bounded.head<2>() *= kFlatV1SpeedLimit / speed;
            bounded.z() = std::clamp(cmd.z(), -0.3, 0.3);
        } else if (lateralCommand) {
            bounded << 0.0, std::clamp(cmd.y(), -lateralLimit, lateralLimit), 0.0;
        } else if (policy.filtered_targets) {
            bounded << std::clamp(cmd.x(), -0.3, 0.3), 0.0, std::clamp(cmd.z(), -0.3, 0.3);
        }
        const std::size_t feedbackOffset = local ? 0 : 3;
        for (std::size_t i = 0; i < 3; ++i) {
            if (!local) obs[i] = static_cast<float>((*velocity)[i]);
            obs[feedbackOffset + i] = static_cast<float>(checked(imu[4 + i]->get_value()));
            obs[feedbackOffset + 3 + i] = static_cast<float>(gravity[i]);
            obs[feedbackOffset + 6 + i] = static_cast<float>(bounded[i]);
        }
        for (std::size_t j = 0; j < joints.size(); ++j) {
            obs[feedbackOffset + 9 + j] = static_cast<float>(q[j] - nominalPose[j]);
            obs[feedbackOffset + 21 + j] = static_cast<float>(dq[j]);
            obs[feedbackOffset + 33 + j] = raw[j];
        }
        if (mode == Mode::FootTrackingMpc) {
            if (!feet.allFinite()) throw std::runtime_error("Invalid MPC foot trajectory");
            for (int leg = 0; leg < 4; ++leg) {
                if (contact[leg] != 0 && contact[leg] != 1) throw std::runtime_error("Invalid planned contact");
                for (int axis = 0; axis < 3; ++axis) obs[48 + 3 * leg + axis] = static_cast<float>(feet(axis, leg));
                obs[60 + leg] = static_cast<float>(contact[leg]);
            }
        }
        if (mode == Mode::PureGait) {
            constexpr double tau = 6.2831853071795864769;
            const double phase = tau * std::remainder(checked(gaitCycle), 1.0);
            obs[48] = static_cast<float>(std::sin(phase));
            obs[49] = static_cast<float>(std::cos(phase));
        }
        if (hybrid) {
            elapsed = hybrid->host_elapsed_ns * kSecondsPerNanosecond;
            previousHybridHostNs = hybrid->host_elapsed_ns;
            if (!flat_v1)
                nextHybridHostNs = (hybrid->host_elapsed_ns / kControllerPeriodNs + 1) * kControllerPeriodNs;
        } else if (started) {
            const double tick = policy.filtered_targets ? kControllerPeriod : dt;
            elapsed += tick;
            sinceInference += tick;
        }
        const bool inferenceDue = flat_v1 ? hybrid->elapsed_ns % kPolicyPeriodNs == 0
                                : hybrid ? hybrid->elapsed_ns >= nextHybridPolicyNs
                                         : !started || sinceInference + 1.e-12 >= kPeriod;
        if (smooth && inferenceDue) {
            const auto reference = smoothReference.step(*measurement, bounded);
            std::copy(reference.begin(), reference.end(), obs.begin() + 48);
        } else if (hybrid && inferenceDue) {
            const auto current = hybrid->wave.sampleSynchronizedTrot(hybrid->elapsed_ns);
            const auto next = hybrid->wave.sampleSynchronizedTrot(hybrid->elapsed_ns + kPolicyPeriodNs);
            const double interval = started
                ? (hybrid->elapsed_ns - previousHybridPolicyNs) * kSecondsPerNanosecond : kPeriod;
            if (flat_v1) {
                const auto policy_ns = hybrid->elapsed_ns;
                const auto attitude = rot.normalized();
                const Eigen::Vector3d forward = attitude * Eigen::Vector3d::UnitX();
                const Eigen::Vector3d gyro(imu[4]->get_value(), imu[5]->get_value(), imu[6]->get_value());
                sysu219::wbc::Vec12 joints_leg_major;
                double nominal_error = 0.0;
                for (std::size_t j = 0; j < q.size(); ++j) {
                    joints_leg_major[3 * kTrimLegToActor[j % 4] + j / 4] = q[j];
                    nominal_error = std::max(nominal_error, std::abs(q[j] - nominalPose[j]));
                }
                double heading_com_x = std::numeric_limits<double>::quiet_NaN();
                Eigen::Vector3d com;
                if (hybrid->geometry && hybrid->geometry->centerOfMassBody(joints_leg_major, com) &&
                    forward.head<2>().squaredNorm() > 1.e-8)
                    heading_com_x = forward.head<2>().normalized().dot((attitude * com).head<2>());
                const bool settled = hybrid->velocity.head<2>().squaredNorm() <= 0.09 * 0.09 &&
                                     std::abs((attitude * gyro).z()) <= 0.25;
                const auto reference = standardTrotReference.step(
                    bounded, hybrid->wave, policy_ns, heading_com_x, settled, nominal_error);
                std::copy(reference.begin(), reference.end(), obs.begin() + kProprioceptionWidth);
                const auto& motion = standardTrotReference.policyCommand();
                const auto& recovery = standardTrotReference.recoveryCommand();
                const auto& cue = recovery.isZero(0.) ? motion : recovery;
                for (std::size_t axis = 0; axis < 3; ++axis)
                    obs[6 + axis] = static_cast<float>(cue[axis]);
                const double imuYaw = std::atan2(forward.y(), forward.x());
                if (started) {
                    if (!walk_heading_latched) {
                        walk_heading = imuYaw;
                        walk_heading_latched = true;
                    }
                    walk_heading = std::remainder(walk_heading + kPeriod * motion.z(), kTwoPi);
                }
                obs[kHybridVelocityOnlyWidth] = 0.f;
                obs[kHybridFixedstandPitchWidth] = walk_heading_latched
                    ? static_cast<float>(std::remainder(walk_heading - imuYaw, kTwoPi)) : 0.f;
            }
            if (!hybrid_velocity_only || forwardHold) {
                if (!started) {
                    hybridPositionOrigin = hybrid->position;
                    hybridEntryYaw = hybrid->yaw;
                    hybridHeading << std::cos(hybrid->yaw), std::sin(hybrid->yaw);
                }
                const Eigen::Vector3d delta = hybrid->position - hybridPositionOrigin;
                const float x = static_cast<float>(hybridHeading.dot(delta.head<2>()));
                const float y = static_cast<float>(-hybridHeading.y() * delta.x() + hybridHeading.x() * delta.y());
                if (!hybrid_velocity_only) {
                    obs[kLocalGaitWidth] = x;
                    obs[kLocalGaitWidth + 1] = y;
                    if (!hybrid_filtered_odometry) obs[kLocalGaitWidth + 2] = static_cast<float>(delta.z());
                }
                if (hybrid_filtered_odometry || forwardHold) {
                    Eigen::Vector2d v = hybrid->velocity.head<2>();
                    if (!v.allFinite()) v.setZero();
                    // The training filter sees both XY vectors in the same fixed entry-yaw frame.
                    const PlanarOdometryHold::Sample measurement{
                        x, y,
                        static_cast<float>(hybridHeading.dot(v)),
                        static_cast<float>(-hybridHeading.y() * v.x() + hybridHeading.x() * v.y())};
                    if ((hybrid_xy_hold || forwardHold) && started) {
                        for (const float value : measurement) checked(value);
                        const bool idle = (cmd.array() == 0.).all() && (!forwardHold || elapsed >= transition);
                        const auto trim = planarHold.advance(measurement, idle, hybrid->yaw - hybridEntryYaw);
                        if (!lateralCommand) bounded.head<2>() += trim;
                        bounded.x() = std::clamp(bounded.x(), -0.3, 0.3);
                        obs[feedbackOffset + 6] = static_cast<float>(bounded.x());
                        obs[feedbackOffset + 7] = static_cast<float>(bounded.y());
                    }
                    if (hybrid_filtered_odometry) {
                        if (!started) {
                            hybridOdometryFirstPole = hybridOdometrySecondPole = measurement;
                        } else {
                            for (std::size_t i = 0; i < measurement.size(); ++i) {
                                auto& first = hybridOdometryFirstPole[i];
                                auto& second = hybridOdometrySecondPole[i];
                                first += kHybridOdometryAlpha * (measurement[i] - first);
                                second += kHybridOdometryAlpha * (first - second);
                            }
                        }
                        std::copy(hybridOdometrySecondPole.begin(), hybridOdometrySecondPole.end(), obs.begin() + kLocalGaitWidth);
                    }
                }
            }
            if (hybrid_velocity || hybrid_velocity_only) {
                // Match the actor's current odometry heading frame for XY and world Z.
                const double c = std::cos(hybrid->yaw), s = std::sin(hybrid->yaw);
                const auto& v = hybrid->velocity;
                const std::array<float, 3> measured{
                    static_cast<float>(c * v.x() + s * v.y()),
                    static_cast<float>(-s * v.x() + c * v.y()),
                    static_cast<float>(v.z())};
                if (hybrid_velocity_only) {
                    if (!started) {
                        hybridFilteredVelocity = measured;
                    } else {
                        for (std::size_t i = 0; i < measured.size(); ++i)
                            hybridFilteredVelocity[i] += kHybridVelocityOnlyAlpha * (measured[i] - hybridFilteredVelocity[i]);
                    }
                    std::copy(hybridFilteredVelocity.begin(), hybridFilteredVelocity.end(), obs.begin() + kLocalGaitWidth);
                    if (hybrid_fixedstand_pitch) {
                        const bool standing = isFixedstandStandingCommand(bounded);
                        const double desiredPitch = standing && !hybrid_fixedstand_cycle_motion
                            ? kFixedstandStandingPitch : 0.;
                        const double maxStep = started ? kFixedstandPitchSlew * interval : 0.;
                        fixedstandPitchTarget += std::clamp(desiredPitch - fixedstandPitchTarget, -maxStep, maxStep);
                        obs[kHybridVelocityOnlyWidth] = static_cast<float>(fixedstandPitchTarget);
                    }
                    if (use_standing_cycle_feedback) {
                        const auto period_ns = std::llround(hybrid->wave.getGaitPeriod() / kSecondsPerNanosecond);
                        const auto motion = standingCycleMotion.update(
                            hybrid->position.head<2>(), hybrid->yaw, bounded, hybrid->elapsed_ns, period_ns);
                        std::copy(motion.begin(), motion.end(), obs.begin() + kHybridFixedstandPitchWidth);
                    } else if (hybrid_fixedstand_cycle_motion) {
                        // Key 7 diagnostic: zero heading error and all three cycle-rate inputs.
                        std::fill(obs.begin() + kHybridFixedstandPitchWidth, obs.end(), 0.0f);
                    }
                } else {
                    std::copy(measured.begin(), measured.end(), obs.begin() + kHybridPositionWidth);
                }
            }
            if (!flat_v1) {
                const auto reference = localReference.stepSynchronized(bounded, current.cycle, next.contact, next.phase,
                    interval, hybrid->wave.get_t_stance(), hybrid->wave.get_t_swing());
                std::copy(reference.begin(), reference.end(), obs.begin() + kProprioceptionWidth);
            }
            previousHybridPolicyNs = hybrid->elapsed_ns;
            if (!flat_v1)
                nextHybridPolicyNs = (hybrid->elapsed_ns / kPolicyPeriodNs + 1) * kPolicyPeriodNs;
        } else if (local && inferenceDue) {
            const auto reference = localReference.step(bounded);
            std::copy(reference.begin(), reference.end(), obs.begin() + kProprioceptionWidth);
        }
        for (int64_t i = 0; i < policy.width; ++i) checked(obs[i]);
        if (inferenceDue) {
            if (supermimic) captureActorHistory();
            if (supermimic_heading_feedback) captureActorHeading(hybrid->yaw, bounded);
            infer();
            inferred = true;
            sinceInference = std::max(0., sinceInference - kPeriod * std::floor((sinceInference + 1.e-12) / kPeriod));
            for (std::size_t j = 0; j < joints.size(); ++j)
                goal[j] = std::clamp(nominalPose[j] + 0.25 * raw[j], lower[j / 4], upper[j / 4]);
        }
        // The 50-Hz policy holds the blended target across five main-control ticks.
        if (!policy.pure || inferred) {
            const double u = std::clamp(elapsed / transition, 0., 1.);
            blend = u * u * (3. - 2. * u);
        }
        struct Command { double pos, kp, kd; };
        std::array<Command, 12> commands{};
        for (std::size_t j = 0; j < joints.size(); ++j) {
            double pos = startPos[j] + blend * (goal[j] - startPos[j]);
            if (policy.filtered_targets) {
                const double ratio = hostInterval / kTargetTimeConstant;
                const double decay = std::exp(-ratio);
                const double coupling = ratio * decay;
                const double alpha = -std::expm1(-ratio);
                // Exact hold discretization of the two equal continuous poles.
                smoothedPos[j] = decay * smoothedPos[j] + coupling * firstPole[j] + (alpha - coupling) * pos;
                firstPole[j] += alpha * (pos - firstPole[j]);
                pos = smoothedPos[j];
            }
            const double targetKp = policy.pure ? 260.0 : kKp[j / 4];
            const double targetKd = flat_v1 ? 4.6 : policy.pure ? 3.8 : 4.5;
            const double kp = startKp[j] + blend * (targetKp - startKp[j]);
            const double kd = startKd[j] + blend * (targetKd - startKd[j]);
            const double tau = checked(kp * (pos - q[j]) - kd * dq[j]);
            // Preserve the held joint goal. Scale both PD gains only if the
            // estimated joint effort would exceed the URDF or training speed curve.
            // Beyond no-load speed the motor may brake, but cannot drive further.
            const auto [lo, hi] = ppoEffortBounds(dq[j]);
            const double scale = tau == 0. ? 1. : std::clamp(tau, lo, hi) / tau;
            commands[j] = {checked(pos), checked(kp * scale), checked(kd * scale)};
        }
        // Commit only after validating all twelve outputs.
        for (std::size_t j = 0; j < joints.size(); ++j) {
            joints[j].pos->set_value(commands[j].pos);
            joints[j].vel->set_value(0.);
            joints[j].kp->set_value(commands[j].kp);
            joints[j].kd->set_value(commands[j].kd);
            joints[j].effort->set_value(0.);
        }
        started = true;
    }
};

FlatPpoTracker::FlatPpoTracker(CtrlInterfaces& interfaces, Mode mode, const std::string& model_name) {
    try {
        const auto path = std::filesystem::path(ament_index_cpp::get_package_share_directory("sysu219_guide_controller"))
            / "model" / (model_name.empty() ? std::string(policyFor(mode).model) : model_name);
        if (!model_name.empty() && !std::filesystem::is_regular_file(path)) {
            if (interfaces.node)
                RCLCPP_INFO(interfaces.node->get_logger(), "Optional PPO model unavailable: %s", path.c_str());
            return;
        }
        impl_ = std::make_unique<Impl>(interfaces, mode, path);
    } catch (const std::exception& e) {
        if (interfaces.node)
            RCLCPP_ERROR(interfaces.node->get_logger(), "PPO model %s unavailable: %s",
                         model_name.empty() ? "for the startup profile" : model_name.c_str(), e.what());
    }
}

Eigen::Vector3d FlatPpoTracker::boundCommand(const Eigen::Vector3d& command) {
    Eigen::Vector3d result = command;
    for (int i = 0; i < 3; ++i) {
        if (std::isfinite(command[i])) result[i] = std::clamp(command[i], -kCommandLimit[i], kCommandLimit[i]);
    }
    return result;
}

FlatPpoTracker::~FlatPpoTracker() = default;
bool FlatPpoTracker::ready() const { return impl_ && !impl_->fault; }
bool FlatPpoTracker::didInfer() const { return ready() && impl_->inferred; }
bool FlatPpoTracker::readFilteredHorizontalVelocity(Eigen::Vector2d& headingVelocity) const {
    if (!didInfer() || !impl_->hybrid_velocity_only) return false;
    const auto& velocity = impl_->hybridFilteredVelocity;
    headingVelocity << velocity[0], velocity[1];
    return true;
}
bool FlatPpoTracker::usesEqualHybridPhases() const { return impl_ && impl_->equal_hybrid_phases; }
double FlatPpoTracker::hybridLateralSpeedLimit() const { return ready() ? impl_->lateralSpeedLimit() : 0.; }

void FlatPpoTracker::reset() {
    if (!impl_) return;
    impl_->started = false;
    impl_->fault = false;
    impl_->inferred = false;
    impl_->elapsed = impl_->sinceInference = impl_->sinceHostTick = impl_->blend = 0.;
    impl_->nextHybridPolicyNs = impl_->previousHybridPolicyNs = 0;
    impl_->nextHybridHostNs = impl_->previousHybridHostNs = 0;
    impl_->smoothReference.reset();
    impl_->localReference.reset();
    impl_->hybridOdometryFirstPole.fill(0.f);
    impl_->hybridOdometrySecondPole.fill(0.f);
    impl_->hybridFilteredVelocity.fill(0.f);
    impl_->fixedstandPitchTarget = 0.;
    impl_->walk_heading_latched = false;
    impl_->walk_heading = 0.;
    impl_->standardTrotReference.reset();
    impl_->standingCycleMotion.reset();
    impl_->planarHold.reset();
    impl_->raw.fill(0.f);
    impl_->actorInput.fill(0.f);
    impl_->superMimicHeadingAnchor = 0.;
    impl_->superMimicWasTurning = impl_->superMimicWasMoving = false;
}

bool FlatPpoTracker::step(double dt, const Eigen::Vector3d& velocity, const Eigen::Vector3d& cmd,
                          const Eigen::Matrix<double, 3, 4>& feet, const Eigen::Matrix<int, 4, 1>& contacts, double gaitCycle) {
    if (!ready() || impl_->mode == Mode::LocalGait || impl_->mode == Mode::HybridGait) return false;
    try {
        impl_->update(dt, &velocity, cmd, feet, contacts, gaitCycle);
        return true;
    } catch (const std::exception& e) {
        impl_->fault = true;
        RCLCPP_ERROR(impl_->io.node->get_logger(), "PPO actuator fault: %s", e.what());
        return false;
    }
}

bool FlatPpoTracker::stepSmooth(double dt, const Eigen::Vector3d& velocity, const Eigen::Vector3d& cmd,
                                const SmoothGaitReference::Measurement& measurement) {
    if (!ready() || impl_->mode != Mode::SmoothGait) return false;
    try {
        impl_->update(dt, &velocity, cmd, Eigen::Matrix<double, 3, 4>::Zero(),
                      Eigen::Matrix<int, 4, 1>::Zero(), 0., &measurement);
        return true;
    } catch (const std::exception& e) {
        impl_->fault = true;
        RCLCPP_ERROR(impl_->io.node->get_logger(), "Smooth PPO actuator fault: %s", e.what());
        return false;
    }
}

bool FlatPpoTracker::stepLocal(double dt, const Eigen::Vector3d& cmd) {
    if (!ready() || impl_->mode != Mode::LocalGait) return false;
    try {
        impl_->update(dt, nullptr, cmd, Eigen::Matrix<double, 3, 4>::Zero(),
                      Eigen::Matrix<int, 4, 1>::Zero(), 0.);
        return true;
    } catch (const std::exception& e) {
        impl_->fault = true;
        RCLCPP_ERROR(impl_->io.node->get_logger(), "Local PPO actuator fault: %s", e.what());
        return false;
    }
}

bool FlatPpoTracker::stepHybrid(double dt, const Eigen::Vector3d& cmd, const Eigen::Vector3d& positionWorld,
                               const Eigen::Vector3d& velocityWorld, double yawWorld,
                               std::int64_t gaitElapsedNs, std::int64_t hostElapsedNs, const WaveGenerator& wave,
                               sysu219::wbc::FloatingBaseModel* geometry) {
    if (!ready() || impl_->mode != Mode::HybridGait) return false;
    try {
        const Impl::HybridMeasurement measurement{
            positionWorld, velocityWorld, yawWorld, gaitElapsedNs, hostElapsedNs, wave, geometry};
        impl_->update(dt, nullptr, cmd, Eigen::Matrix<double, 3, 4>::Zero(),
                      Eigen::Matrix<int, 4, 1>::Zero(), 0., nullptr, &measurement);
        return true;
    } catch (const std::exception& e) {
        impl_->fault = true;
        RCLCPP_ERROR(impl_->io.node->get_logger(), "%s actuator fault: %s",
                     impl_->supermimic ? "SuperMimic" : "Hybrid PPO", e.what());
        return false;
    }
}

bool FlatPpoTracker::usesFlatV1() const { return impl_ && impl_->flat_v1; }

const std::array<int, 4>& FlatPpoTracker::plannedContactPreview() const {
    return impl_->standardTrotReference.previewContacts();
}

bool FlatPpoTracker::readAttitudeTrimInput(bool hardware,
        sysu219_guide_controller::BodyAttitudeTrim::Input& input) const {
    if (!ready() || !impl_->flat_v1 || !impl_->walk_heading_latched) return false;
    const auto& imu = impl_->imu;
    const Eigen::Quaterniond attitude(imu[0]->get_value(), imu[1]->get_value(),
                                      imu[2]->get_value(), imu[3]->get_value());
    const Eigen::Vector3d gyro(imu[4]->get_value(), imu[5]->get_value(), imu[6]->get_value());
    if (!attitude.coeffs().allFinite() || attitude.norm() < 0.5 || attitude.norm() > 1.5 ||
        !gyro.allFinite()) return false;
    input.body_to_world = attitude.normalized().toRotationMatrix();
    input.reference_to_world = Eigen::AngleAxisd(impl_->walk_heading, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    input.angular_velocity_world = input.body_to_world * gyro;
    input.reference_angular_velocity_world.z() = impl_->standardTrotReference.policyCommand().z();
    for (std::size_t leg = 0; leg < input.feet.size(); ++leg) {
        auto& foot = input.feet[leg];
        for (std::size_t axis = 0; axis < 3; ++axis) {
            const auto& joint = impl_->joints[4 * axis + kTrimLegToActor[leg]];
            const double speed = joint.dq->get_value();
            const auto [lower, upper] = ppoEffortBounds(speed);
            const double kp = joint.kp->get_value();
            // 真机给 MIT 编码误差和下个控制周期的位置变化留出余量。
            const double reserve = hardware ? 1.0 + kp * std::abs(speed) * kControllerPeriod : 0.0;
            foot.effort_lower(axis) = std::min(0.0, lower + reserve);
            foot.effort_upper(axis) = std::max(0.0, upper - reserve);
            foot.pd_effort(axis) = kp * (joint.pos->get_value() - joint.q->get_value()) +
                joint.kd->get_value() * (joint.vel->get_value() - speed);
        }
    }
    return true;
}

void FlatPpoTracker::writeAttitudeTrimEffort(
        const sysu219_guide_controller::BodyAttitudeTrim::FeetMatrix& effort) {
    for (std::size_t leg = 0; leg < kTrimLegToActor.size(); ++leg)
        for (std::size_t axis = 0; axis < 3; ++axis)
            impl_->joints[4 * axis + kTrimLegToActor[leg]].effort->set_value(effort(axis, leg));
}
