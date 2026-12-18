#include "sysu219_guide_controller/FSM/StateTrotting.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <string>
#include <utility>
#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/create_publisher.hpp>

#include "sysu219_guide_controller/common/mathTools.h"
#include "sysu219_guide_controller/control/CtrlComponent.h"
#include "sysu219_guide_controller/robot/QuadrupedRobot.h"

namespace {
constexpr double kSolvePeriod = 0.008;       // original 125 Hz MPC
constexpr double kPredictionStep = 0.020;    // original 20 ms MPC grid
constexpr double kMaxPlanAge = 0.020;       // one policy interval
constexpr double kGaitHeight = 0.07;
constexpr double kFlatV1KeyboardSpeedLimit = 0.15;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesPerRadian = 180.0 / kPi;
constexpr double kNanosecondsPerSecond = 1.0e9;
constexpr std::int64_t kCyclePoseIntervalNs = 4'000'000;
constexpr std::int64_t kVelocityLabelPeriodNs = 100'000'000;
constexpr std::size_t kVelocityLabelCapacity = 160;
constexpr std::size_t kYawArcSegments = 12;
using VelocityMarker = visualization_msgs::msg::Marker;
using VelocityMarkers = visualization_msgs::msg::MarkerArray;

using Trim = sysu219_guide_controller::BodyAttitudeTrim;
constexpr Trim::Gains kV3TrimGainLimit{12.0, 58.0, 5.0, 18.5, 46.5, 13.5};

void limitV3TrimToTraining(Trim::Config& config, double gain_multiplier) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
        config.attitude_kp(axis) = std::min(config.attitude_kp(axis), gain_multiplier * kV3TrimGainLimit[axis]);
        config.rate_kd(axis) = std::min(config.rate_kd(axis), gain_multiplier * kV3TrimGainLimit[axis + 3]);
    }
    config.max_moment_nm = std::min(config.max_moment_nm, 40.0);
    config.max_delta_force_n = std::min(config.max_delta_force_n, 40.0);
    config.max_delta_force_rate_n_per_s = std::min(config.max_delta_force_rate_n_per_s, 250.0);
    config.max_effort_nm = std::min(config.max_effort_nm, 20.5);
    config.max_effort_rate_nm_per_s = std::min(config.max_effort_rate_nm_per_s, 100.0);
    config.friction = std::min(config.friction, 0.28);
    config.min_normal_n = std::max(config.min_normal_n, 15.0);
}

sysu219_guide_controller::BodyAttitudeTrim::Config readAttitudeTrimConfig(
        rclcpp_lifecycle::LifecycleNode& node) {
    sysu219_guide_controller::BodyAttitudeTrim::Config config;
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;  // YAML 可用 10 或 10.0。
    descriptor.read_only = true;
    const auto read = [&](const char* key, double fallback, bool allow_zero = false) {
        const std::string name = std::string("attitude_trim.") + key;
        if (!node.has_parameter(name))
            node.declare_parameter(name, rclcpp::ParameterValue(fallback), descriptor);
        const auto parameter = node.get_parameter(name);
        const double value = parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
            ? static_cast<double>(parameter.as_int()) : parameter.as_double();
        if (!std::isfinite(value) || value < 0.0 || (!allow_zero && value == 0.0))
            throw std::invalid_argument("invalid value for " + name);
        return value;
    };
    config.attitude_kp << read("kp_roll", config.attitude_kp.x(), true),
                          read("kp_pitch", config.attitude_kp.y(), true),
                          read("kp_yaw", config.attitude_kp.z(), true);
    config.rate_kd << read("kd_roll", config.rate_kd.x(), true),
                      read("kd_pitch", config.rate_kd.y(), true),
                      read("kd_yaw", config.rate_kd.z(), true);
    config.max_moment_nm = read("max_moment_nm", config.max_moment_nm);
    config.friction = read("friction", config.friction);
    config.min_normal_n = read("min_normal_n", config.min_normal_n);
    config.max_delta_force_n = read("max_delta_force_n", config.max_delta_force_n);
    config.max_delta_force_rate_n_per_s = read("max_delta_force_rate_n_per_s", config.max_delta_force_rate_n_per_s);
    config.max_effort_nm = read("max_effort_nm", config.max_effort_nm);
    config.max_effort_rate_nm_per_s = read("max_effort_rate_nm_per_s", config.max_effort_rate_nm_per_s);
    return config;
}

double unwrapYaw(double yaw, double reference) {
    return reference + std::remainder(yaw - reference, 2.0 * kPi);
}

void updateVelocityArrow(VelocityMarker& marker, const rclcpp::Time& time, const Vec3& position,
                         const Eigen::Vector2d& velocity, double height, double length_per_speed) {
    marker.header.stamp = time;
    const double speed = std::hypot(velocity.x(), velocity.y());
    if (!std::isfinite(speed) || speed < 0.001) {
        marker.action = VelocityMarker::DELETE;
        return;
    }
    marker.action = VelocityMarker::ADD;
    const double length = std::min(length_per_speed * speed, 1.20);
    const double scale = length / speed;
    auto& start = marker.points[0];
    start.x = position.x();
    start.y = position.y();
    start.z = position.z() + height;
    auto& end = marker.points[1];
    end = start;
    end.x += scale * velocity.x();
    end.y += scale * velocity.y();
    marker.scale.x = std::min(0.018, 0.25 * length);
    marker.scale.y = std::min(0.048, 0.60 * length);
    marker.scale.z = std::min(0.065, 0.40 * length);
}

void updateYawArc(VelocityMarker& marker, const rclcpp::Time& time, const Vec3& position, double yaw_rate) {
    marker.header.stamp = time;
    if (std::abs(yaw_rate) * kDegreesPerRadian < 0.1) {
        marker.action = VelocityMarker::DELETE;
        return;
    }
    marker.action = VelocityMarker::ADD;
    constexpr double radius = 0.30;
    const double sweep = std::clamp(8.0 * yaw_rate, -0.75 * kPi, 0.75 * kPi);
    const double arc_length = radius * std::abs(sweep);
    marker.scale.x = std::min(0.012, 0.20 * arc_length);
    const auto point_at = [&](double angle) {
        geometry_msgs::msg::Point point;
        point.x = position.x() + radius * std::cos(angle);
        point.y = position.y() + radius * std::sin(angle);
        point.z = position.z() + 0.18;
        return point;
    };
    // Use a fixed world axis for the arc, so instantaneous heading wobble does not rotate it.
    auto tip = point_at(0.0);
    for (std::size_t i = 0; i < kYawArcSegments; ++i) {
        marker.points[2 * i] = tip;
        tip = point_at(sweep * static_cast<double>(i + 1) / kYawArcSegments);
        marker.points[2 * i + 1] = tip;
    }
    const double c = std::cos(sweep), s = std::sin(sweep);
    const double head_length = std::min(0.06, 0.40 * arc_length);
    const double signed_head = std::copysign(head_length, sweep);
    const double half_width = 0.45 * head_length;
    for (std::size_t i = 0; i < 2; ++i) {
        auto wing = tip;
        const double side = i == 0 ? -half_width : half_width;
        wing.x += signed_head * s + side * c;
        wing.y -= signed_head * c - side * s;
        marker.points[2 * (kYawArcSegments + i)] = wing;
        marker.points[2 * (kYawArcSegments + i) + 1] = tip;
    }
}
}

StateTrotting::StateTrotting(CtrlInterfaces& interfaces, CtrlComponent& components, bool pure_gait,
                             bool smooth_gait, bool local_gait, bool hybrid_gait)
    : FSMState(FSMStateName::TROTTING, "ppo_trotting", interfaces),
      components_(components), pure_gait_(pure_gait), smooth_gait_(smooth_gait), local_gait_(local_gait),
      hybrid_gait_(hybrid_gait), tracker_(interfaces, hybrid_gait_ ? FlatPpoTracker::Mode::HybridGait :
          local_gait_ ? FlatPpoTracker::Mode::LocalGait :
          smooth_gait_ ? FlatPpoTracker::Mode::SmoothGait :
          pure_gait_ ? FlatPpoTracker::Mode::PureGait :
          (interfaces.node->get_parameter("mpc_ppo_foot_tracking").as_bool() ?
               FlatPpoTracker::Mode::FootTrackingMpc : FlatPpoTracker::Mode::FlatMpc),
          hybrid_gait_ && interfaces.node->get_parameter("flat_v1_enabled").as_bool()
              ? "pure_hybrid_gait_key5.onnx" : ""),
      active_tracker_(hybrid_gait_ ? nullptr : &tracker_),
      stand_(interfaces.node->get_parameter("stand_pos").as_double_array()) {
    if (tracker_.usesFlatV1()) {
        attitude_trim_gazebo_ = interfaces.node->get_parameter("use_sim_time").as_bool() &&
            interfaces.node->get_parameter("attitude_trim_gazebo").as_bool();
        if (!components_.attitude_trim_hardware && !attitude_trim_gazebo_) {
            RCLCPP_ERROR(interfaces.node->get_logger(), "V1 unavailable: missing attitude trim profile");
        } else {
            try {
                auto config = readAttitudeTrimConfig(*interfaces.node);
                limitV3TrimToTraining(config, 1.5);
                attitude_trim_ = Trim(config);
                flat_v1_wave_ = std::make_shared<WaveGenerator>(
                    WaveGenerator::kLevelDiagonalTrotPeriod, WaveGenerator::kLevelDiagonalTrotStanceRatio,
                    Vec4(0., 0.5, 0.5, 0.));
                RCLCPP_INFO(interfaces.node->get_logger(),
                    "SuperMimic V1 ready on key 5, obs[74] pitch 0 rad, Kp 260 / Kd 4.6, trim 250 Hz");
            } catch (const std::exception& error) {
                RCLCPP_ERROR(interfaces.node->get_logger(), "V1 disabled: %s", error.what());
            }
        }
    } else if (hybrid_gait_ && tracker_.ready()) {
        for (std::size_t i = 0; i < hybrid_policy_keys_.size(); ++i) {
            const auto name = "pure_hybrid_gait_key" + std::to_string(hybrid_policy_keys_[i]) + ".onnx";
            auto slot = std::make_unique<FlatPpoTracker>(interfaces, FlatPpoTracker::Mode::HybridGait, name);
            if (!slot->ready()) continue;
            if (slot->usesEqualHybridPhases() != tracker_.usesEqualHybridPhases()) {
                RCLCPP_WARN(interfaces.node->get_logger(), "Ignoring %s: incompatible shared gait clock",
                            name.c_str());
                continue;
            }
            hybrid_trackers_[i] = std::move(slot);
        }
    }
    if (flat_v1_wave_) {
        first_trim_effort_ = std::make_shared<std::atomic<double>>(0.0);
        trim_report_ = interfaces.node->create_wall_timer(std::chrono::milliseconds(500),
            [effort = first_trim_effort_, logger = interfaces.node->get_logger()] {
                const double peak = effort->load(std::memory_order_relaxed);
                if (peak > 0.0) {
                    effort->store(-1.0, std::memory_order_relaxed);
                    RCLCPP_INFO(logger, "[SuperMimic V1] 首帧非零姿态补偿，关节前馈峰值 %.3f N·m", peak);
                }
            });
    }
    if (attitude_trim_gazebo_) {
        gazebo_trim_contacts_ = std::make_shared<realtime_tools::RealtimeBuffer<GazeboTrimContacts>>();
        gazebo_trim_subscription_ = interfaces.node->create_subscription<Reference>(
            "/sysu219/gazebo_trim_contacts", rclcpp::QoS(1).best_effort(),
            [buffer = gazebo_trim_contacts_](const Reference& msg) {
                GazeboTrimContacts sample;
                if (msg.data.size() == 5 && std::isfinite(msg.data[0])) {
                    sample.stamp_s = msg.data[0];
                    sample.received_at = std::chrono::steady_clock::now();
                    for (std::size_t leg = 0; leg < sample.contact.size(); ++leg)
                        sample.contact[leg] = msg.data[leg + 1] == 1.0;
                }
                buffer->writeFromNonRT(sample);
            });
    }
    motion_subscription_ = interfaces.node->create_subscription<control_input_msgs::msg::Inputs>(
        "/trotting_motion_input", rclcpp::QoS(1),
        [buffer = motion_](const control_input_msgs::msg::Inputs& msg) {
            buffer->writeFromNonRT({msg.lx, msg.ly, msg.rx, msg.command, std::chrono::steady_clock::now()});
        });
    auto status = rclcpp::create_publisher<std_msgs::msg::Empty>(
        interfaces.node, "/trotting_active", rclcpp::QoS(1).best_effort());
    trotting_active_ = std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Empty>>(status);
    if (hybrid_gait_) {
        auto publisher = rclcpp::create_publisher<VelocityMarkers>(
            interfaces.node, "/ppo/filtered_horizontal_velocity", rclcpp::QoS(1).reliable());
        velocity_markers_pub_ = std::make_unique<realtime_tools::RealtimePublisher<VelocityMarkers>>(publisher);
        auto& markers = velocity_markers_pub_->msg_.markers;
        markers.resize(4);
        auto& marker = markers[0];
        marker.header.frame_id = "world";
        marker.ns = "ppo_filtered_horizontal_velocity";
        marker.type = VelocityMarker::ARROW;
        marker.pose.orientation.w = 1.0;
        marker.color.r = 1.0f;
        marker.color.g = 0.55f;
        marker.color.b = 0.08f;
        marker.color.a = 1.0f;
        marker.points.resize(2);
        marker.lifetime = rclcpp::Duration::from_seconds(0.30);

        auto& label = markers[1];
        label.header.frame_id = marker.header.frame_id;
        label.ns = marker.ns;
        label.id = 1;
        label.type = VelocityMarker::TEXT_VIEW_FACING;
        label.action = VelocityMarker::ADD;
        label.pose.orientation.w = 1.0;
        label.scale.z = 0.055;
        label.color.r = 0.97f;
        label.color.g = 0.97f;
        label.color.b = 0.97f;
        label.color.a = 1.0f;
        label.lifetime = marker.lifetime;
        label.text.reserve(kVelocityLabelCapacity);

        auto& cycle = markers[2];
        cycle = marker;
        cycle.id = 2;
        cycle.color.r = 0.35f;
        cycle.color.g = 1.0f;
        cycle.color.b = 0.40f;

        auto& yaw_marker = markers[3];
        yaw_marker = marker;
        yaw_marker.id = 3;
        yaw_marker.type = VelocityMarker::LINE_LIST;
        yaw_marker.color.r = 0.80f;
        yaw_marker.color.g = 0.55f;
        yaw_marker.color.b = 1.0f;
        yaw_marker.points.resize(2 * (kYawArcSegments + 2));
    }
    if (pure_gait_) return;
    gait_ = std::make_unique<GaitGenerator>(components, this);
    markers_ = std::make_unique<quadruped_controller::FootMarkerPublisher>(interfaces.node);
    max_load_.reserve(128);
    min_load_.reserve(128);
    if (interfaces.node->get_parameter("use_sim_time").as_bool()) {
        reference_pub_ = rclcpp::create_publisher<Reference>(
            interfaces.node, "/mpc_ppo/reference", rclcpp::QoS(10));
        realtime_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Reference>>(reference_pub_);
        realtime_pub_->msg_.data.resize(20);
    }
}

bool StateTrotting::isHybridPolicyKey(int key) {
    return key == kFlatV1Key || std::find(hybrid_policy_keys_.begin(), hybrid_policy_keys_.end(), key) != hybrid_policy_keys_.end();
}

bool StateTrotting::selectHybridPolicy(int key) {
    if (!hybrid_gait_) return false;
    if (tracker_.usesFlatV1()) {
        if (key != kFlatV1Key || !primaryPolicyReady()) return false;
        active_tracker_ = &tracker_;
        selected_key_ = key;
        return true;
    }
    const auto found = std::find(hybrid_policy_keys_.begin(), hybrid_policy_keys_.end(), key);
    if (found == hybrid_policy_keys_.end()) return false;
    auto* slot = hybrid_trackers_[found - hybrid_policy_keys_.begin()].get();
    if (!slot || !slot->ready()) return false;
    active_tracker_ = slot;
    selected_key_ = key;
    return true;
}

bool StateTrotting::jointFeedbackValid() const {
    if (ctrl_interfaces_.joint_position_state_interface_.size() != 12 ||
        ctrl_interfaces_.joint_velocity_state_interface_.size() != 12) return false;
    for (int i = 0; i < 12; ++i) {
        if (!std::isfinite(ctrl_interfaces_.joint_position_state_interface_[i].get().get_value()) ||
            !std::isfinite(ctrl_interfaces_.joint_velocity_state_interface_[i].get().get_value())) return false;
    }
    return true;
}

void StateTrotting::updateSynchronizedGaitClock(const rclcpp::Time& time, const rclcpp::Duration& period) {
    // State estimation and both gait paths sample the same first trotting tick.
    if (first_) gait_start_ns_ = time.nanoseconds();
    gait_elapsed_ns_ = std::max<std::int64_t>(0, time.nanoseconds() - gait_start_ns_);
    const bool flat_v1 = active_tracker_ && active_tracker_->usesFlatV1();
    // The guide is already scheduled at 250 Hz. Use one shared tick for the
    // wave, contact preview and actor, even if a callback arrives a few us early.
    gait_phase_ns_ = flat_v1 ? (first_ ? 0 : gait_phase_ns_ + FlatPpoTracker::kFlatV1ControlNs)
                             : gait_elapsed_ns_;
    auto& wave = *components_.wave_generator_;
    wave.updateSynchronizedTrot(gait_phase_ns_, period.seconds());
    if (flat_v1) {
        // A swing is only allowed if the preceding policy preview latched it.
        const auto& preview = active_tracker_->plannedContactPreview();
        for (std::size_t leg = 0; leg < preview.size(); ++leg) {
            if (preview[leg] && !wave.contact_(leg)) {
                wave.contact_(leg) = 1;
                wave.phase_(leg) = 0.5;
            }
        }
    }
}

void StateTrotting::enter() {
    first_ = true;
    fault_ = false;
    last_plan_s_ = last_tick_s_ = -1.0;
    last_velocity_label_ns_ = -1;
    resetCycleDisplay();
    entry_at_ = std::chrono::steady_clock::now();
    last_plan_contact_.setZero();
    contact_.setOnes();
    if (active_tracker_) active_tracker_->reset();
    ctrl_interfaces_.control_inputs_.command = 0;
    if (!ready() || !jointFeedbackValid()) {
        fail("actor or joint feedback unavailable at entry");
        return;
    }
    if (active_tracker_->usesFlatV1()) {
        components_.wave_generator_.swap(flat_v1_wave_);
        flat_v1_clock_active_ = true;
        attitude_trim_.reset();
    }
    if (hybrid_gait_)
        RCLCPP_INFO(ctrl_interfaces_.node->get_logger(), "[HYBRID] entered with policy key %d, period %.3f s",
                    selected_key_, components_.wave_generator_->getGaitPeriod());
    if (local_gait_) return;
    components_.wave_generator_->status_ = WaveStatus::STANCE_ALL;
    if (pure_gait_) return;
    if (!components_.convex_mpc_) {
        fail("MPC policy selected without configuring its solver");
        return;
    }
    components_.convex_mpc_->reset();
    auto& estimator = *components_.estimator_;
    position_goal_ = estimator.getPosition();
    rotation_ = estimator.getRotation();
    yaw_goal_ = estimator.getYaw();
    yaw_rate_goal_ = 0.0;
    velocity_goal_.setZero();
    height_elapsed_ = 0.0;
    entry_height_ = position_goal_.z();
    feet_hold_ = estimator.getFeetPos();
    raw1_ = raw2_ = filtered1_ = filtered2_ = gyro_ = estimator.getGyro();
    if (!position_goal_.allFinite() || !rotation_.allFinite() || !std::isfinite(yaw_goal_) ||
        !feet_hold_.allFinite() || !gyro_.allFinite()) {
        fail("invalid estimator state at entry");
        return;
    }
    feedback_contacts_ = components_.contact_feedback_enabled;
    coordinator_.reset(feet_hold_);
    gait_->setNominalStand(stand_, RotMat::Identity());
    gait_->restart();
}

Vec3 StateTrotting::requestedVelocityBody() const {
    Vec3 command = Vec3::Zero();
    auto motion = *motion_->readFromRT();
    if (motion.received_at >= entry_at_ &&
        std::chrono::steady_clock::now() - motion.received_at <= std::chrono::milliseconds(250)) {
        const bool flat_v1 = active_tracker_ && active_tracker_->usesFlatV1();
        // The keyboard tags held forward, lateral and yaw axes in /trotting_motion_input.
        // Older publishers still supply all three motion values directly.
        constexpr std::int32_t kKeyboardHeldAxesTag = 0x100;
        constexpr std::int32_t kForwardHeld = 1 << 0, kLateralHeld = 1 << 1, kYawHeld = 1 << 2;
        constexpr auto kAxisMask = kForwardHeld | kLateralHeld | kYawHeld;
        const bool keyboard_motion = (motion.keyboard_axes & ~kAxisMask) == kKeyboardHeldAxesTag;
        if (flat_v1 && keyboard_motion) {
            // Decode the released axes as zero targets. The experience trot
            // shapes these together with all other velocity commands at 50 Hz.
            if (!(motion.keyboard_axes & kForwardHeld)) motion.ly = 0.0;
            if (!(motion.keyboard_axes & kLateralHeld)) motion.lx = 0.0;
            if (!(motion.keyboard_axes & kYawHeld)) motion.rx = 0.0;
        }
        const double lateralLimit = hybrid_gait_ && active_tracker_ ? active_tracker_->hybridLateralSpeedLimit() : 0.;
        if (lateralLimit > 0.0 && std::isfinite(motion.lx) && motion.lx != 0.0) {
            command.y() = lateralLimit * std::clamp(motion.lx, -1.0, 1.0);
            if (!flat_v1) return command;
        }
        const double forward_limit = flat_v1 ? FlatPpoTracker::kFlatV1SpeedLimit : 0.3;
        if (std::isfinite(motion.ly)) command.x() = forward_limit * std::clamp(motion.ly, -1.0, 1.0);
        if (std::isfinite(motion.rx)) command.z() = -0.3 * std::clamp(motion.rx, -1.0, 1.0);
        if (flat_v1 && keyboard_motion) {
            const double speed = std::hypot(command.x(), command.y());
            command.head<2>() *= kFlatV1KeyboardSpeedLimit /
                std::max(speed, FlatPpoTracker::kFlatV1SpeedLimit);
        }
    }
    return command;
}

void StateTrotting::updateMotion(double dt) {
    Vec3 command = Vec3::Zero();
    if (!(feedback_contacts_ && coordinator_.recovering())) command = requestedVelocityBody();
    yaw_rate_goal_ = command.z();
    velocity_goal_ = rotz(components_.estimator_->getYaw()) * Vec3(command.x(), 0., 0.);
    position_goal_.head<2>() += dt * velocity_goal_.head<2>();
    yaw_goal_ += dt * yaw_rate_goal_;
    const double duration = components_.wave_generator_->getGaitPeriod();
    if (first_) initial_height_ = position_.z();
    const double u = std::min(1.0, height_elapsed_ / duration);
    const double delta = entry_height_ - initial_height_;
    position_goal_.z() = initial_height_ + delta * u*u*u * (10.0 + u*(-15.0 + 6.0*u));
    velocity_goal_.z() = delta * 30.0 * u*u * (1.0-u)*(1.0-u) / duration;
    height_elapsed_ = std::min(duration, height_elapsed_ + dt);
}

bool StateTrotting::updatePlan(double now, const Vec34& measured_feet) {
    auto& mpc = *components_.convex_mpc_;
    const auto& wave = *components_.wave_generator_;
    const double age = now - last_plan_s_;
    if (last_plan_s_ >= 0.0 && (age < 0.0 || age > kMaxPlanAge + 1e-9)) return false;
    const bool loading = feedback_contacts_ &&
        ((coordinator_.load().array() < 1.0) && (contact_.array() == 1)).any();
    if (!first_ && age + 1e-9 < kSolvePeriod && contact_ == last_plan_contact_ && !loading) return true;

    for (int leg = 0; leg < 4; ++leg)
        if (contact_(leg)) feet_hold_.col(leg) = measured_feet.col(leg);
    const double period = wave.getGaitPeriod();
    auto table = wave.getMpcContactTable(mpc.predictionSteps(kPredictionStep, period), kPredictionStep);
    Vec4 caps = Vec4::Constant(mpc.normalForceMax());
    if (feedback_contacts_) {
        coordinator_.preview(table, max_load_, min_load_, kPredictionStep, mpc.normalForceMax());
        caps = coordinator_.load() * mpc.normalForceMax();
    }
    mpc.solveFromDogWrench(position_goal_, feet_hold_, gait_->getEndFeetPos(), contact_, table,
        kPredictionStep, period, position_, velocity_, rotation_, rotation_ * gyro_,
        rotz(yaw_goal_), velocity_goal_, caps,
        feedback_contacts_ ? &max_load_ : nullptr, feedback_contacts_ ? &min_load_ : nullptr);
    if (!mpc.getPreviewBodyCommand(command_)) return false;
    // Matches the Flat PPO training velocity-command distribution (m/s, m/s, rad/s).
    // Keep one shared bounded value for actor inference and trajectory replay.
    command_ = FlatPpoTracker::boundCommand(command_);
    last_plan_s_ = now;
    last_plan_contact_ = contact_;
    return true;
}

void StateTrotting::run(const rclcpp::Time& time, const rclcpp::Duration& period) {
    if (fault_) return;
    try {
        const double dt = period.seconds();
        const double now = time.seconds();
        if (!std::isfinite(dt) || dt <= 0.0 || dt > kMaxPlanAge + 1e-9 ||
            !std::isfinite(now) || (last_tick_s_ >= 0.0 && now <= last_tick_s_)) {
            fail("control clock stalled or exceeded one actor period");
            return;
        }
        last_tick_s_ = now;
        if (local_gait_) {
            if (!active_tracker_->stepLocal(dt, requestedVelocityBody())) {
                fail("local gait actor rejected feedback or action");
                return;
            }
            if (active_tracker_->didInfer()) publishTrottingActive();
            first_ = false;
            return;
        }
        auto& estimator = *components_.estimator_;
        auto& wave = *components_.wave_generator_;
        if (hybrid_gait_) {
            const Vec3 position = estimator.getPosition();
            const Vec3 velocity = estimator.getVelocity();
            const double yaw = estimator.getYaw();
            auto* geometry = active_tracker_->usesFlatV1() && components_.robot_model_
                ? components_.robot_model_->wbc_model_.get() : nullptr;
            if (!active_tracker_->stepHybrid(dt, requestedVelocityBody(), position, velocity,
                                             yaw, gait_phase_ns_, gait_elapsed_ns_, wave, geometry)) {
                fail("hybrid gait actor rejected synchronized phase, odometry or action");
                return;
            }
            if (active_tracker_->usesFlatV1()) updateAttitudeTrim(now, dt);
            recordCyclePose(position.head<2>(), yaw);
            if (active_tracker_->didInfer()) {
                publishTrottingActive();
                publishVelocityMarkers(time, position, velocity, yaw, wave.getGaitPeriod());
            }
            first_ = false;
            return;
        }
        if (pure_gait_) {
            if (first_) wave.startTrotFromStand();
            const Vec3 velocity_world = estimator.getVelocity();
            const Vec3 measured = estimator.getRotation().transpose() * velocity_world;
            const Vec3 command = requestedVelocityBody();
            bool accepted;
            if (smooth_gait_) {
                const SmoothGaitReference::Measurement reference{
                    estimator.getPosition(), velocity_world, estimator.getYaw(), estimator.getDYaw(),
                    estimator.getFeetPos()
                };
                accepted = active_tracker_->stepSmooth(dt, measured, command, reference);
            } else {
                const double cycle = wave.getPhaseControlTime() / wave.getGaitPeriod();
                accepted = active_tracker_->step(dt, measured, command, Vec34::Zero(), VecInt4::Zero(), cycle);
            }
            if (!accepted) {
                fail("pure gait actor rejected feedback or action");
                return;
            }
            if (active_tracker_->didInfer()) publishTrottingActive();
            first_ = false;
            return;
        }
        position_ = estimator.getPosition();
        velocity_ = estimator.getVelocity();
        rotation_ = estimator.getRotation();
        const Vec3 raw = estimator.getGyro();
        const Vec34 measured_feet = estimator.getFeetPos();
        if (!position_.allFinite() || !velocity_.allFinite() || !rotation_.allFinite() ||
            !raw.allFinite() || !measured_feet.allFinite() || !jointFeedbackValid()) {
            fail("invalid robot feedback");
            return;
        }
        // Original MPC gyro filter uses the configured control rate, independent of scheduler jitter.
        const double k = std::tan(M_PI * 20.0 / ctrl_interfaces_.frequency_);
        const double a = 1.0 + std::sqrt(2.0)*k + k*k;
        gyro_ = (k*k * (raw + 2.0*raw1_ + raw2_) - 2.0*(k*k-1.0)*filtered1_
               - (1.0-std::sqrt(2.0)*k+k*k)*filtered2_) / a;
        raw2_ = raw1_; raw1_ = raw; filtered2_ = filtered1_; filtered1_ = gyro_;

        if (feedback_contacts_ && !coordinator_.update(dt, wave, components_.contact_observation,
                components_.contact_observation_ready, measured_feet, components_.convex_mpc_->normalForceMax(),
                components_.convex_mpc_->nominalWeight(), last_plan_s_ >= 0.0)) {
            fail(coordinator_.reason());
            return;
        }
        contact_ = feedback_contacts_ ? coordinator_.support() : wave.contact_;
        updateMotion(dt);
        gait_->setGait(velocity_goal_.head<2>(), yaw_rate_goal_, kGaitHeight);
        gait_->generate(feet_goal_, feet_velocity_, feedback_contacts_ ? &coordinator_.motionContact() : nullptr,
                       feedback_contacts_ ? &coordinator_.phase() : nullptr);
        if (feedback_contacts_) coordinator_.filterTargets(feet_goal_, feet_velocity_);
        if (coordinator_.fault() || !feet_goal_.allFinite() || !updatePlan(now, measured_feet)) {
            fail("no fresh, finite contact and MPC preview");
            return;
        }

        const Vec34 feet_body = rotation_.transpose() * (feet_goal_.colwise() - position_);
        const Vec3 velocity_body = rotation_.transpose() * velocity_;
        if (!active_tracker_->step(dt, velocity_body, command_, feet_body, contact_)) {
            fail("PPO inference or command validation failed");
            return;
        }
        if (active_tracker_->didInfer()) {
            publishTrottingActive();
            publishReference(now, feet_body);
        }
        if (++marker_tick_ == 10) {
            marker_tick_ = 0;
            std::array<geometry_msgs::msg::Point, 4> points;
            for (int leg = 0; leg < 4; ++leg) {
                points[leg].x = feet_goal_(0, leg);
                points[leg].y = feet_goal_(1, leg);
                points[leg].z = feet_goal_(2, leg);
            }
            markers_->update(points);
            markers_->publish();
        }
        first_ = false;
    } catch (const std::exception& error) {
        fail(error.what());
    }
}

void StateTrotting::publishTrottingActive() {
    if (trotting_active_->trylock()) trotting_active_->unlockAndPublish();
}

void StateTrotting::resetCycleDisplay() {
    next_raw_cycle_pose_ = raw_cycle_pose_count_ = 0;
    next_cycle_pose_ = cycle_pose_count_ = 0;
    cycle_display_filter_.reset();
}

void StateTrotting::recordCyclePose(const Eigen::Vector2d& position, double yaw) {
    if (!position.allFinite() || !std::isfinite(yaw)) {
        resetCycleDisplay();
        return;
    }
    if (raw_cycle_pose_count_ > 0) {
        const auto& last = raw_cycle_poses_[(next_raw_cycle_pose_ + kCycleMedianSamples - 1) % kCycleMedianSamples];
        if (gait_elapsed_ns_ / kCyclePoseIntervalNs == last.elapsed_ns / kCyclePoseIntervalNs) return;
    }
    raw_cycle_poses_[next_raw_cycle_pose_] = {gait_elapsed_ns_, position, yaw};
    next_raw_cycle_pose_ = (next_raw_cycle_pose_ + 1) % kCycleMedianSamples;
    raw_cycle_pose_count_ = std::min(raw_cycle_pose_count_ + 1, kCycleMedianSamples);
    if (raw_cycle_pose_count_ < kCycleMedianSamples) return;

    // Give the causal median the central sample's stamp so both endpoints remain phase-aligned.
    const auto& center = raw_cycle_poses_[(next_raw_cycle_pose_ + kCycleMedianSamples / 2) % kCycleMedianSamples];
    const auto capacity = cycle_poses_.size();
    const double yaw_reference = cycle_pose_count_ == 0 ? center.yaw
        : cycle_poses_[(next_cycle_pose_ + capacity - 1) % capacity].yaw;
    std::array<double, kCycleMedianSamples> x, y, heading;
    for (std::size_t i = 0; i < kCycleMedianSamples; ++i) {
        const auto& raw = raw_cycle_poses_[i];
        x[i] = raw.position.x();
        y[i] = raw.position.y();
        heading[i] = unwrapYaw(raw.yaw, yaw_reference);
    }
    const auto median = [](auto& values) {
        const auto middle = values.begin() + kCycleMedianSamples / 2;
        std::nth_element(values.begin(), middle, values.end());
        return *middle;
    };
    cycle_poses_[next_cycle_pose_] = {center.elapsed_ns, Eigen::Vector2d(median(x), median(y)), median(heading)};
    next_cycle_pose_ = (next_cycle_pose_ + 1) % capacity;
    cycle_pose_count_ = std::min(cycle_pose_count_ + 1, capacity);
}

bool StateTrotting::readCycleRates(double period_s, CycleRates& rates) const {
    if (cycle_pose_count_ < 2) return false;
    // Match WaveGenerator's integer period, so the lookback lands at the same gait phase.
    const auto period_ns = std::llround(period_s * kNanosecondsPerSecond);
    const auto capacity = cycle_poses_.size();
    const auto oldest = (next_cycle_pose_ + capacity - cycle_pose_count_) % capacity;
    const auto sample = [&](std::size_t offset) -> const CyclePoseSample& {
        return cycle_poses_[(oldest + offset) % capacity];
    };
    std::size_t left = 0, right = cycle_pose_count_ - 1;
    const auto& current = sample(right);
    const auto target_ns = current.elapsed_ns - period_ns;
    if (target_ns < sample(left).elapsed_ns) return false;
    while (right - left > 1) {
        const auto mid = left + (right - left) / 2;
        if (sample(mid).elapsed_ns <= target_ns) left = mid;
        else right = mid;
    }
    const auto& before = sample(left);
    const auto& after = sample(right);
    const double fraction = static_cast<double>(target_ns - before.elapsed_ns) /
                            static_cast<double>(after.elapsed_ns - before.elapsed_ns);
    const Eigen::Vector2d previous = before.position + fraction * (after.position - before.position);
    const double previous_yaw = before.yaw + fraction * (after.yaw - before.yaw);
    const double duration = static_cast<double>(period_ns) / kNanosecondsPerSecond;
    const Eigen::Vector2d velocity = (current.position - previous) / duration;
    const double yaw_rate = (current.yaw - previous_yaw) / duration;
    if (!velocity.allFinite() || !std::isfinite(yaw_rate)) return false;
    rates = {velocity, yaw_rate};
    return true;
}

void StateTrotting::publishVelocityMarkers(const rclcpp::Time& time, const Vec3& position,
                                          const Vec3& raw_velocity, double yaw, double gait_period_s) {
    if (!velocity_markers_pub_) return;
    if (!position.allFinite()) {
        cycle_display_filter_.reset();
        return;
    }
    const auto now_ns = time.nanoseconds();
    CycleRates measured_cycle_rates;
    CycleRates cycle_rates;
    bool has_cycle = false;
    Vec3 cycle_position = position;
    if (readCycleRates(gait_period_s, measured_cycle_rates)) {
        const Eigen::Vector3d rate(measured_cycle_rates.velocity.x(), measured_cycle_rates.velocity.y(),
                                   measured_cycle_rates.yaw_rate);
        if (const auto filtered = cycle_display_filter_.update(rate, now_ns)) {
            cycle_rates.velocity = filtered->head<2>();
            cycle_rates.yaw_rate = filtered->z();
            const auto capacity = cycle_poses_.size();
            cycle_position.head<2>() = cycle_poses_[(next_cycle_pose_ + capacity - 1) % capacity].position;
            has_cycle = true;
        }
    } else {
        cycle_display_filter_.reset();
    }
    if (!velocity_markers_pub_->trylock()) return;

    Eigen::Vector2d filtered_velocity = Eigen::Vector2d::Zero();
    Eigen::Vector2d heading_velocity;
    const bool has_filtered = active_tracker_->readFilteredHorizontalVelocity(heading_velocity);
    if (has_filtered) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        filtered_velocity << c * heading_velocity.x() - s * heading_velocity.y(),
                             s * heading_velocity.x() + c * heading_velocity.y();
    }
    auto& markers = velocity_markers_pub_->msg_.markers;
    updateVelocityArrow(markers[0], time, position, filtered_velocity, 0.36, 6.0);
    updateVelocityArrow(markers[2], time, cycle_position, cycle_rates.velocity, 0.46, 10.0);
    updateYawArc(markers[3], time, cycle_position, cycle_rates.yaw_rate);

    auto& label = markers[1];
    label.header.stamp = time;
    label.pose.position.x = position.x();
    label.pose.position.y = position.y();
    label.pose.position.z = position.z() + 0.59;
    if (last_velocity_label_ns_ < 0 || now_ns - last_velocity_label_ns_ >= kVelocityLabelPeriodNs) {
        char text[kVelocityLabelCapacity];
        char raw[24] = "--", filtered[24] = "--", cycle[24] = "--", yaw_rate[24] = "--";
        const double raw_speed = std::hypot(raw_velocity.x(), raw_velocity.y());
        if (std::isfinite(raw_speed)) std::snprintf(raw, sizeof(raw), "%.1f", 100.0 * raw_speed);
        if (has_filtered) std::snprintf(filtered, sizeof(filtered), "%.1f", 100.0 * filtered_velocity.norm());
        if (has_cycle) {
            std::snprintf(cycle, sizeof(cycle), "%.1f", 100.0 * cycle_rates.velocity.norm());
            const double yaw_deg_s = cycle_rates.yaw_rate * kDegreesPerRadian;
            std::snprintf(yaw_rate, sizeof(yaw_rate), "%+.1f", std::abs(yaw_deg_s) < 0.05 ? 0.0 : yaw_deg_s);
        }
        std::snprintf(text, sizeof(text), "InEKF %s  |  10 Hz %s  |  Cycle %s cm/s\nCycle yaw %s deg/s",
                      raw, filtered, cycle, yaw_rate);
        label.text = text;
        last_velocity_label_ns_ = now_ns;
    }
    velocity_markers_pub_->unlockAndPublish();
}

void StateTrotting::publishReference(double now, const Vec34& feet_body) {
    if (!reference_pub_ || !reference_pub_->get_subscription_count() || !realtime_pub_->trylock()) return;
    auto& data = realtime_pub_->msg_.data;
    data[0] = now;
    for (int axis = 0; axis < 3; ++axis) data[1 + axis] = command_(axis);
    for (int leg = 0; leg < 4; ++leg) {
        for (int axis = 0; axis < 3; ++axis) data[4 + 3*leg + axis] = feet_body(axis, leg);
        data[16 + leg] = contact_(leg);
    }
    realtime_pub_->unlockAndPublish();
}

void StateTrotting::updateAttitudeTrim(double now, double dt) {
    const auto start = std::chrono::steady_clock::now();
    const auto& observed = components_.attitude_trim_contact;
    const bool observer_ready = components_.attitude_trim_contact_ready;
    GazeboTrimContacts truth;
    if (gazebo_trim_contacts_) truth = *gazebo_trim_contacts_->readFromRT();
    const bool truth_ready = truth.stamp_s >= 0.0 && truth.stamp_s <= now + 1e-9 &&
        now - truth.stamp_s <= 0.020 && start - truth.received_at <= std::chrono::milliseconds(30);
    Trim::Input input;
    input.dt_s = dt;
    input.prefer_roll_with_two_contacts = false;
    const bool pose_ready = active_tracker_->readAttitudeTrimInput(components_.attitude_trim_hardware, input);
    const bool calculate = pose_ready && observer_ready && (!attitude_trim_gazebo_ || truth_ready) &&
        gait_elapsed_ns_ >= 500'000'000;
    if (calculate) {
        const auto& robot = *components_.robot_model_;
        const auto& plan = components_.wave_generator_->contact_;
        for (std::size_t leg = 0; leg < input.feet.size(); ++leg) {
            auto& foot = input.feet[leg];
            foot.supporting = observed.support_confirmed[leg] && plan(leg) &&
                (!attitude_trim_gazebo_ || truth.contact[leg]) &&
                robot.getJacobian(static_cast<int>(leg), attitude_trim_jacobian_);
            if (!foot.supporting) continue;
            foot.jacobian_body = attitude_trim_jacobian_.data.topRows<3>();
            // With zero net force the moment is identical about the base or the CoM.
            foot.position_from_com_world =
                input.body_to_world * Vec3(robot.getFeet2BPositions(static_cast<int>(leg)).p.data);
            foot.force_world = input.body_to_world * Eigen::Map<const Vec3>(observed.force_body_N[leg].data());
        }
    }
    Trim::Result result;
    if (calculate) result = attitude_trim_.step(input);
    else attitude_trim_.reset();
    const double compute_us = std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - start).count();
    if (result.valid && compute_us <= 600.0) {
        active_tracker_->writeAttitudeTrimEffort(result.effort);
        if (first_trim_effort_ && first_trim_effort_->load(std::memory_order_relaxed) == 0.0) {
            const double peak = result.effort.cwiseAbs().maxCoeff();
            if (peak > 0.0) first_trim_effort_->store(peak, std::memory_order_relaxed);
        }
    } else {
        active_tracker_->writeAttitudeTrimEffort(Trim::FeetMatrix::Zero());
        if (compute_us > 600.0) attitude_trim_.reset();
    }
}

void StateTrotting::fail(const char* reason) {
    if (active_tracker_ && active_tracker_->usesFlatV1())
        active_tracker_->writeAttitudeTrimEffort(Trim::FeetMatrix::Zero());
    fault_ = true;
    RCLCPP_ERROR(ctrl_interfaces_.node->get_logger(), "[PPO_TROTTING] %s", reason);
}

void StateTrotting::exit() {
    if (flat_v1_clock_active_) {
        active_tracker_->writeAttitudeTrimEffort(Trim::FeetMatrix::Zero());
        attitude_trim_.reset();
        components_.wave_generator_.swap(flat_v1_wave_);
        flat_v1_clock_active_ = false;
    }
    if (active_tracker_) active_tracker_->reset();
    if (hybrid_gait_) {
        active_tracker_ = nullptr;
        selected_key_ = 0;
    }
    if (!local_gait_) components_.wave_generator_->status_ = WaveStatus::STANCE_ALL;
}

FSMStateName StateTrotting::checkChange() {
    if (ctrl_interfaces_.control_inputs_.command == 1 || (fault_ && !jointFeedbackValid()))
        return FSMStateName::PASSIVE;
    if (ctrl_interfaces_.control_inputs_.command == 2 || fault_) return FSMStateName::FIXEDSTAND;
    return FSMStateName::TROTTING;
}
