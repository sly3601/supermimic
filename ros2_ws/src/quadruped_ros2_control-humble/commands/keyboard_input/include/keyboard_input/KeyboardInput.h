//
// Created by biao on 24-9-11.
//


#ifndef KEYBOARDINPUT_H
#define KEYBOARDINPUT_H
#include <array>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <control_input_msgs/msg/inputs.hpp>
#include <std_msgs/msg/empty.hpp>

class KeyboardInput final : public rclcpp::Node {
public:
    KeyboardInput();
    void press(int key, bool repeat);
    void release(int key);
    void releaseMotion();
    void stopMotion();
    void update();
    bool trottingActive() const;

private:
    using Clock = std::chrono::steady_clock;

    struct AxisMotion {
        bool positive_held = false;
        bool negative_held = false;
        Clock::time_point changed_at{};
        float start_fraction = 0.0f;

        int direction() const;
        float fraction(Clock::time_point now) const;
        void setKeys(bool positive, bool negative, Clock::time_point now);
    };

    control_input_msgs::msg::Inputs inputs_;
    rclcpp::Publisher<control_input_msgs::msg::Inputs>::SharedPtr publisher_;
    rclcpp::Publisher<control_input_msgs::msg::Inputs>::SharedPtr motion_publisher_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr trotting_frames_;
    Clock::time_point last_trotting_frame_{};
    Clock::time_point clear_command_at_{};
    bool flat_v1_ = false;
    std::array<AxisMotion, 3> motion_axes_{};
};


#endif //KEYBOARDINPUT_H
