#pragma once

#include <Eigen/Core>
#include <array>

namespace sysu219_guide_controller {

// Incremental contact wrench only. The policy remains responsible for gait and support.
class BodyAttitudeTrim {
public:
    using FeetMatrix = Eigen::Matrix<double, 3, 4>;
    using Gains = std::array<double, 6>;  // Kp roll/pitch/yaw, then Kd roll/pitch/yaw.

    struct Config {
        Eigen::Vector3d attitude_kp{14.0, 14.0, 10.0};  // N m/rad, in reference body axes
        Eigen::Vector3d rate_kd{1.5, 1.5, 1.0};         // N m s/rad, in reference body axes
        double max_moment_nm = 2.0;
        double friction = 0.28;
        double min_normal_n = 15.0;
        double max_delta_force_n = 4.0;
        double max_delta_force_rate_n_per_s = 250.0;
        double max_effort_nm = 0.5;
        double max_effort_rate_nm_per_s = 100.0;
        double max_dt_s = 0.008;
    };

    struct Foot {
        bool supporting = false;  // Confirmed and fresh, independent of the gait plan.
        Eigen::Vector3d position_from_com_world = Eigen::Vector3d::Zero();
        Eigen::Vector3d force_world = Eigen::Vector3d::Zero();  // Ground on robot, +Z up.
        Eigen::Matrix3d jacobian_body = Eigen::Matrix3d::Zero();
        Eigen::Vector3d pd_effort = Eigen::Vector3d::Zero();   // Actual commanded P+D at this sample.
        Eigen::Vector3d effort_lower = Eigen::Vector3d::Zero();  // Limits of P+D+FF.
        Eigen::Vector3d effort_upper = Eigen::Vector3d::Zero();
    };

    struct Input {
        Eigen::Matrix3d body_to_world = Eigen::Matrix3d::Identity();
        Eigen::Matrix3d reference_to_world = Eigen::Matrix3d::Identity();
        Eigen::Vector3d angular_velocity_world = Eigen::Vector3d::Zero();
        Eigen::Vector3d reference_angular_velocity_world = Eigen::Vector3d::Zero();
        std::array<Foot, 4> feet{};
        double dt_s = 0.0;
        bool prefer_roll_with_two_contacts = true;
    };

    enum class Status {
        InvalidInput,
        InsufficientSupport,
        UnsafeBaseline,
        SupportLost,
        DegenerateSupport,
        PreviousInfeasible,
        Applied
    };

    struct Result {
        bool valid = false;
        Status status = Status::InvalidInput;
        int support_count = 0;
        int rejected_contact = 0, rejected_effort = 0, rejected_geometry = 0;
        Eigen::Vector3d requested_moment_world = Eigen::Vector3d::Zero();
        Eigen::Vector3d achieved_moment_world = Eigen::Vector3d::Zero();
        FeetMatrix delta_force_world = FeetMatrix::Zero();
        FeetMatrix effort = FeetMatrix::Zero();  // Joint increments, one column per input foot.
        double scale = 0.0;  // Interpolation to the target along the feasible segment.
        double max_pd_utilization = 0.0;
    };

    BodyAttitudeTrim() = default;
    explicit BodyAttitudeTrim(const Config& config);
    void setGains(const Gains& gains);
    Result step(const Input& input);
    void reset();

private:
    Config config_;
    FeetMatrix previous_force_ = FeetMatrix::Zero();
    FeetMatrix previous_effort_ = FeetMatrix::Zero();
};

}  // namespace sysu219_guide_controller
