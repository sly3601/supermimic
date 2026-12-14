#include "sysu219_guide_controller/control/BodyAttitudeTrim.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>

namespace sysu219_guide_controller {
namespace {

bool validRotation(const Eigen::Matrix3d& rotation) {
    return rotation.allFinite() && rotation.determinant() > 0.0 &&
        (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-3);
}

bool validConfig(const BodyAttitudeTrim::Config& config) {
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    return config.attitude_kp.allFinite() && (config.attitude_kp.array() >= 0.0).all() &&
        config.rate_kd.allFinite() && (config.rate_kd.array() >= 0.0).all() &&
        positive(config.max_moment_nm) && positive(config.friction) && positive(config.min_normal_n) &&
        positive(config.max_delta_force_n) && positive(config.max_delta_force_rate_n_per_s) &&
        positive(config.max_effort_nm) && positive(config.max_effort_rate_nm_per_s) &&
        positive(config.max_dt_s);
}

bool fitsContact(const Eigen::Vector3d& force, const BodyAttitudeTrim::Config& config) {
    const double tangential_limit = config.friction * force.z();
    return force.allFinite() && force.z() >= config.min_normal_n &&
        force.head<2>().squaredNorm() <= tangential_limit * tangential_limit;
}

bool fitsEffort(const Eigen::Vector3d& tau, const BodyAttitudeTrim::Foot& foot) {
    return tau.allFinite() && (tau.array() >= foot.effort_lower.array()).all() &&
        (tau.array() <= foot.effort_upper.array()).all();
}

Eigen::Matrix3d crossMatrix(const Eigen::Vector3d& vector) {
    Eigen::Matrix3d matrix;
    matrix << 0.0, -vector.z(), vector.y(),
        vector.z(), 0.0, -vector.x(),
        -vector.y(), vector.x(), 0.0;
    return matrix;
}

Eigen::Vector3d limitedNorm(const Eigen::Vector3d& vector, double limit) {
    const double norm = vector.stableNorm();
    if (norm > limit) return vector * (limit / norm);
    return vector;
}

}  // namespace

BodyAttitudeTrim::BodyAttitudeTrim(const Config& config) : config_(config) {}

void BodyAttitudeTrim::setGains(const Gains& gains) {
    config_.attitude_kp << gains[0], gains[1], gains[2];
    config_.rate_kd << gains[3], gains[4], gains[5];
}

void BodyAttitudeTrim::reset() {
    previous_force_.setZero();
    previous_effort_.setZero();
}

BodyAttitudeTrim::Result BodyAttitudeTrim::step(const Input& input) {
    Result result;
    const auto fail = [this, &result](Status reason) {
        reset();
        result.status = reason;
        return result;
    };
    if (!validConfig(config_) || !std::isfinite(input.dt_s) || input.dt_s <= 0.0 ||
        input.dt_s > config_.max_dt_s || !validRotation(input.body_to_world) ||
        !validRotation(input.reference_to_world) || !input.angular_velocity_world.allFinite() ||
        !input.reference_angular_velocity_world.allFinite()) {
        return fail(Status::InvalidInput);
    }

    const Eigen::Matrix3d world_to_reference = input.reference_to_world.transpose();
    const Eigen::AngleAxisd attitude_error(input.reference_to_world * input.body_to_world.transpose());
    const Eigen::Vector3d angle_world = attitude_error.angle() * attitude_error.axis();
    const Eigen::Vector3d rate_world = input.reference_angular_velocity_world - input.angular_velocity_world;
    const Eigen::Vector3d requested = input.reference_to_world *
        (config_.attitude_kp.cwiseProduct(world_to_reference * angle_world) +
         config_.rate_kd.cwiseProduct(world_to_reference * rate_world));
    if (!requested.allFinite()) return fail(Status::InvalidInput);
    result.requested_moment_world = limitedNorm(requested, config_.max_moment_nm);

    std::array<int, 4> supported{};
    bool lost_support = false;
    int confirmed_count = 0;
    for (std::size_t leg = 0; leg < input.feet.size(); ++leg) {
        const auto& foot = input.feet[leg];
        if (foot.supporting) {
            ++confirmed_count;
            const bool geometry_ok = foot.position_from_com_world.allFinite() && foot.jacobian_body.allFinite();
            const bool contact_ok = fitsContact(foot.force_world, config_);
            const bool effort_ok = foot.effort_lower.allFinite() && foot.effort_upper.allFinite() &&
                (foot.effort_lower.array() <= foot.effort_upper.array()).all() &&
                fitsEffort(foot.pd_effort, foot);
            if (geometry_ok && contact_ok && effort_ok) {
                supported[result.support_count++] = static_cast<int>(leg);
                continue;
            }
            result.rejected_geometry += !geometry_ok;
            result.rejected_contact += !contact_ok;
            result.rejected_effort += !effort_ok;
        }
        if (!previous_force_.col(leg).isZero(0.0) || !previous_effort_.col(leg).isZero(0.0))
            lost_support = true;
    }
    if (result.support_count < 2)
        return fail(confirmed_count >= 2 ? Status::UnsafeBaseline : Status::InsufficientSupport);
    // A previously loaded foot may now be out of contact or outside its limits.
    // Restart from zero together before applying a balanced correction on the remaining feet.
    if (lost_support) return fail(Status::SupportLost);

    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    std::array<Eigen::Matrix3d, 4> effort_from_force;
    for (int index = 0; index < result.support_count; ++index) {
        const auto leg = supported[index];
        const auto& foot = input.feet[leg];
        for (int joint = 0; joint < 3; ++joint) {
            const double pd = foot.pd_effort[joint];
            if (pd == 0.0) continue;
            const double bound = pd > 0.0 ? foot.effort_upper[joint] : foot.effort_lower[joint];
            result.max_pd_utilization = std::max(result.max_pd_utilization, pd / bound);
        }
        center += foot.position_from_com_world;
        effort_from_force[leg] = -foot.jacobian_body.transpose() * input.body_to_world.transpose();
    }
    center /= result.support_count;

    FeetMatrix target = FeetMatrix::Zero();
    if (result.support_count == 2) {
        const auto first = supported[0];
        const auto second = supported[1];
        const Eigen::Vector3d line = input.feet[first].position_from_com_world -
            input.feet[second].position_from_com_world;
        const double line_squared = line.squaredNorm();
        if (!std::isfinite(line_squared) || line_squared < 1e-6) return fail(Status::DegenerateSupport);
        const Eigen::Vector3d axis = line / std::sqrt(line_squared);
        const Eigen::Matrix3d attainable = Eigen::Matrix3d::Identity() - axis * axis.transpose();
        Eigen::Vector3d moment = attainable * result.requested_moment_world;

        if (input.prefer_roll_with_two_contacts) {
            // The legacy profile gives roll priority in the attainable plane.
            const Eigen::Vector3d roll = input.reference_to_world.col(0);
            const Eigen::Vector3d attainable_roll = attainable * roll;
            const double roll_norm = attainable_roll.norm();
            if (roll_norm > 1e-3) {
                const Eigen::Vector3d direction = attainable_roll / roll_norm;
                const double wanted = std::clamp(roll.dot(result.requested_moment_world) / roll_norm,
                                                 -config_.max_moment_nm, config_.max_moment_nm);
                moment += direction * (wanted - moment.dot(direction));
            }
        }
        moment = limitedNorm(moment, result.requested_moment_world.norm());
        target.col(first) = moment.cross(line) / line_squared;
        target.col(second) = -target.col(first);
    } else {
        std::array<Eigen::Matrix3d, 4> moment_from_force;
        Eigen::Matrix3d gram = Eigen::Matrix3d::Zero();
        for (int index = 0; index < result.support_count; ++index) {
            const auto leg = supported[index];
            auto& map = moment_from_force[leg];
            map = crossMatrix(input.feet[leg].position_from_com_world - center);
            gram.noalias() += map * map.transpose();
        }
        if (!gram.allFinite() || gram.trace() < 1e-6) return fail(Status::DegenerateSupport);
        gram.diagonal().array() += 1e-6;
        const Eigen::LLT<Eigen::Matrix3d> solver(gram);
        if (solver.info() != Eigen::Success) return fail(Status::DegenerateSupport);
        const Eigen::Vector3d dual = solver.solve(result.requested_moment_world);
        for (int index = 0; index < result.support_count; ++index) {
            const auto leg = supported[index];
            target.col(leg).noalias() = moment_from_force[leg].transpose() * dual;
        }
        // Centered moment arms give a zero-sum force allocation. Remove the
        // floating-point remainder before using the result as a candidate.
        target.col(supported[result.support_count - 1]) -= target.rowwise().sum().eval();
    }
    if (!target.allFinite()) return fail(Status::DegenerateSupport);

    const FeetMatrix direction = target - previous_force_;
    Eigen::Vector3d previous_moment = Eigen::Vector3d::Zero();
    Eigen::Vector3d moment_direction = Eigen::Vector3d::Zero();
    for (int index = 0; index < result.support_count; ++index) {
        const auto leg = supported[index];
        const auto& point = input.feet[leg].position_from_com_world;
        previous_moment += point.cross(previous_force_.col(leg));
        moment_direction += point.cross(direction.col(leg));
    }
    const double max_force_step = config_.max_delta_force_rate_n_per_s * input.dt_s;
    const double max_effort_step = config_.max_effort_rate_nm_per_s * input.dt_s;
    const auto feasible = [&](double scale) {
        const Eigen::Vector3d moment = previous_moment + scale * moment_direction;
        if (!moment.allFinite() || moment.norm() > config_.max_moment_nm) return false;
        for (int index = 0; index < result.support_count; ++index) {
            const auto leg = supported[index];
            const auto& foot = input.feet[leg];
            const Eigen::Vector3d force_step = scale * direction.col(leg);
            const Eigen::Vector3d force = previous_force_.col(leg) + force_step;
            const Eigen::Vector3d effort = effort_from_force[leg] * force;
            if (force_step.squaredNorm() > max_force_step * max_force_step ||
                force.squaredNorm() > config_.max_delta_force_n * config_.max_delta_force_n ||
                !fitsContact(foot.force_world + force, config_) ||
                !fitsEffort(foot.pd_effort + effort, foot) ||
                effort.cwiseAbs().maxCoeff() > config_.max_effort_nm ||
                (effort - previous_effort_.col(leg)).cwiseAbs().maxCoeff() > max_effort_step) return false;
        }
        return true;
    };
    if (!feasible(0.0)) return fail(Status::PreviousInfeasible);

    result.scale = 1.0;
    if (!feasible(1.0)) {
        // These limits are convex along the interpolation segment. A bounded
        // line search preserves the zero-force-sum constraint even at saturation.
        double low = 0.0;
        double high = 1.0;
        for (int step = 0; step < 12; ++step) {
            const double middle = (low + high) / 2.0;
            if (feasible(middle)) low = middle;
            else high = middle;
        }
        result.scale = low;
    }

    result.delta_force_world = previous_force_ + result.scale * direction;
    result.achieved_moment_world = previous_moment + result.scale * moment_direction;
    for (int index = 0; index < result.support_count; ++index) {
        const auto leg = supported[index];
        result.effort.col(leg).noalias() = effort_from_force[leg] * result.delta_force_world.col(leg);
    }
    previous_force_ = result.delta_force_world;
    previous_effort_ = result.effort;
    result.valid = true;
    result.status = Status::Applied;
    return result;
}

}  // namespace sysu219_guide_controller
