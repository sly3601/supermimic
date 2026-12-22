//
// Created by biao on 24-9-11.
//

#include <keyboard_input/KeyboardInput.h>

#include <QApplication>
#include <QKeyEvent>
#include <QLabel>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cstdint>

namespace {
constexpr double hold_threshold_seconds = 0.10;
constexpr double ramp_seconds = 3.0 - hold_threshold_seconds;
constexpr auto trotting_timeout = std::chrono::milliseconds(250);

enum Axis { Forward, Lateral, Turn };
// Optional held-axis bits on /trotting_motion_input for the flat V1 actor.
constexpr std::int32_t kKeyboardHeldAxesTag = 0x100;

struct MotionKey {
    int key;
    Axis axis;
    bool positive;
};

constexpr std::array<MotionKey, 6> motion_keys{{
    {Qt::Key_W, Forward, true}, {Qt::Key_S, Forward, false},
    {Qt::Key_Z, Lateral, true}, {Qt::Key_C, Lateral, false},
    {Qt::Key_D, Turn, true}, {Qt::Key_A, Turn, false},
}};

const MotionKey* findMotionKey(int key) {
    const auto match = std::find_if(motion_keys.begin(), motion_keys.end(),
                                    [key](const MotionKey& binding) { return binding.key == key; });
    return match == motion_keys.end() ? nullptr : &*match;
}

class KeyboardWindow final : public QWidget {
public:
    explicit KeyboardWindow(KeyboardInput& input) : input_(input) {
        setWindowTitle(QStringLiteral("SYSU219 键盘控制"));
        setFocusPolicy(Qt::StrongFocus);
        auto* layout = new QVBoxLayout(this);
        layout->addWidget(&status_);
        layout->addWidget(new QLabel(QStringLiteral("W/S 前后   Z/C 左右   A/D 转向"), this));
        layout->addWidget(new QLabel(QStringLiteral("支持组合键的策略可同时控制三轴，各轴长按 3 秒到上限"), this));
        layout->addWidget(new QLabel(QStringLiteral("1 被动   2 固定姿态   8 趴下   空格清零"), this));
        layout->addWidget(new QLabel(QStringLiteral("真机平地   4 C-14200     5 S-14450     2 回固定站姿"), this));
        layout->addWidget(new QLabel(QStringLiteral("Gazebo 平地 5     旧步态 hybrid 3 / 4 / 6 / 7 / 9"), this));
        refreshStatus();
    }

    void refreshStatus() {
        status_.setText(input_.trottingActive() ? QStringLiteral("正在踏步 · 运动键已启用")
                                               : QStringLiteral("运动键等待进入踏步"));
    }

private:
    void keyPressEvent(QKeyEvent* event) override {
        if (event->matches(QKeySequence::Close) ||
            (event->key() == Qt::Key_C && event->modifiers() == Qt::ControlModifier)) {
            close();
        } else if (!(event->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier))) {
            input_.press(event->key(), event->isAutoRepeat());
        }
    }

    void keyReleaseEvent(QKeyEvent* event) override {
        if (!event->isAutoRepeat()) input_.release(event->key());
    }

    void focusOutEvent(QFocusEvent* event) override {
        input_.releaseMotion();
        QWidget::focusOutEvent(event);
    }

    KeyboardInput& input_;
    QLabel status_;
};
}  // namespace

KeyboardInput::KeyboardInput() : Node("keyboard_input_node") {
    publisher_ = create_publisher<control_input_msgs::msg::Inputs>("/control_input", 10);
    motion_publisher_ = create_publisher<control_input_msgs::msg::Inputs>("/trotting_motion_input", 1);
    trotting_frames_ = create_subscription<std_msgs::msg::Empty>(
        "/trotting_active", rclcpp::QoS(1).best_effort(),
        [this](const std_msgs::msg::Empty&) { last_trotting_frame_ = Clock::now(); });
}

bool KeyboardInput::trottingActive() const {
    return last_trotting_frame_ != Clock::time_point{} && Clock::now() - last_trotting_frame_ < trotting_timeout;
}

int KeyboardInput::AxisMotion::direction() const {
    return static_cast<int>(positive_held) - static_cast<int>(negative_held);
}

float KeyboardInput::AxisMotion::fraction(Clock::time_point now) const {
    if (changed_at == Clock::time_point{}) return 0.0f;
    const float target = direction();
    const double elapsed = std::chrono::duration<double>(now - changed_at).count();
    const double ramp_elapsed = target == 0.0f ? elapsed : elapsed - hold_threshold_seconds;
    const float step = static_cast<float>(std::max(ramp_elapsed, 0.0) / ramp_seconds);
    return start_fraction + std::clamp(target - start_fraction, -step, step);
}

void KeyboardInput::AxisMotion::setKeys(bool positive, bool negative, Clock::time_point now) {
    const int previous = direction();
    const float before_change = fraction(now);
    positive_held = positive;
    negative_held = negative;
    if (direction() != previous) {
        start_fraction = before_change;
        changed_at = now;
    }
}

void KeyboardInput::press(int key, bool repeat) {
    if (!rclcpp::ok()) return;
    if (const auto* binding = findMotionKey(key)) {
        if (!repeat && trottingActive()) {
            // Legacy policies accept exactly one key until its release ramp ends.
            if (!flat_v1_ && std::any_of(motion_axes_.begin(), motion_axes_.end(), [](const AxisMotion& axis) {
                    return axis.changed_at != Clock::time_point{};
                })) return;
            auto& axis = motion_axes_[binding->axis];
            axis.setKeys(axis.positive_held || binding->positive,
                         axis.negative_held || !binding->positive, Clock::now());
        }
        return;
    }

    if ((key >= Qt::Key_0 && key <= Qt::Key_9) || key == Qt::Key_V) {
        if (repeat) return;
        const int command = key == Qt::Key_V ? 5 : key == Qt::Key_0 ? 10 : key - Qt::Key_0;
        if (trottingActive() && ((command >= 3 && command <= 7) || command == 9)) return;
        stopMotion();
        last_trotting_frame_ = {};
        inputs_ = control_input_msgs::msg::Inputs{};
        flat_v1_ = command == 4 || command == 5;
        inputs_.command = command;
        publisher_->publish(inputs_);
        clear_command_at_ = Clock::now() + std::chrono::milliseconds(20);
        return;
    }

    if (key == Qt::Key_Space) {
        if (repeat) return;
        stopMotion();
        inputs_ = control_input_msgs::msg::Inputs{};
        clear_command_at_ = {};
        publisher_->publish(inputs_);
        return;
    }

    if (trottingActive() || inputs_.command != 0) return;
    constexpr float step = 0.05f;
    switch (key) {
        case Qt::Key_I: inputs_.ry = std::min(inputs_.ry + step, 1.0f); break;
        case Qt::Key_K: inputs_.ry = std::max(inputs_.ry - step, -1.0f); break;
        case Qt::Key_J: inputs_.rx = std::max(inputs_.rx - step, -1.0f); break;
        case Qt::Key_L: inputs_.rx = std::min(inputs_.rx + step, 1.0f); break;
        default: return;
    }
    publisher_->publish(inputs_);
}

void KeyboardInput::release(int key) {
    if (const auto* binding = findMotionKey(key)) {
        auto& axis = motion_axes_[binding->axis];
        axis.setKeys(axis.positive_held && !binding->positive,
                     axis.negative_held && binding->positive, Clock::now());
    }
}

void KeyboardInput::releaseMotion() {
    const auto now = Clock::now();
    for (auto& axis : motion_axes_) axis.setKeys(false, false, now);
}

void KeyboardInput::stopMotion() {
    motion_axes_ = {};
    if (rclcpp::ok()) motion_publisher_->publish(control_input_msgs::msg::Inputs{});
}

void KeyboardInput::update() {
    const auto now = Clock::now();
    if (clear_command_at_ != Clock::time_point{} && now >= clear_command_at_) {
        inputs_.command = 0;
        clear_command_at_ = {};
        publisher_->publish(inputs_);
    }

    if (std::none_of(motion_axes_.begin(), motion_axes_.end(), [](const AxisMotion& axis) {
            return axis.changed_at != Clock::time_point{};
        })) return;
    if (!trottingActive()) {
        stopMotion();
        return;
    }

    control_input_msgs::msg::Inputs motion;
    motion.ly = motion_axes_[Forward].fraction(now);
    motion.lx = motion_axes_[Lateral].fraction(now);
    motion.rx = motion_axes_[Turn].fraction(now);
    if (flat_v1_) {
        motion.command = kKeyboardHeldAxesTag;
        for (std::size_t axis = 0; axis < motion_axes_.size(); ++axis) {
            if (motion_axes_[axis].direction() != 0) motion.command |= (1 << axis);
        }
    }
    if (motion.ly == 0.0f && motion.lx == 0.0f && motion.rx == 0.0f &&
        std::none_of(motion_axes_.begin(), motion_axes_.end(), [](const AxisMotion& axis) {
            return axis.positive_held || axis.negative_held;
        })) {
        stopMotion();
        return;
    }
    motion_publisher_->publish(motion);
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    QApplication app(argc, argv);
    auto input = std::make_shared<KeyboardInput>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(input);

    KeyboardWindow window(*input);
    window.show();
    window.setFocus();
    QTimer timer;
    timer.setTimerType(Qt::PreciseTimer);
    QObject::connect(&timer, &QTimer::timeout, [&] {
        if (!rclcpp::ok()) {
            app.quit();
            return;
        }
        executor.spin_some();
        input->update();
        window.refreshStatus();
    });
    timer.start(20);

    const int result = app.exec();
    if (rclcpp::ok()) {
        input->stopMotion();
        rclcpp::shutdown();
    }
    return result;
}
