#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <memory>
#include <cmath>
#include <algorithm>

// ============================================================================
// gamepad_teleop — differential-drive (two-wheel) teleop
//
// Robot: IvastBot, differential drive. It can drive forward/backward
// (linear.x) and rotate in place (angular.z). It CANNOT strafe sideways,
// so linear.y is never published.
//
// Tuned for a DragonRise Inc. "TGZ Controller" (USB ID 0079:181c), a generic
// USB gamepad. Verify the axis/button indices below against your own pad with:
//   ros2 topic echo /joy        (or)   jstest /dev/input/js0
// and override any that differ via launch parameters — no recompile needed.
//
// Default control scheme:
//   Left stick  Y (axis 1) : forward / backward   (linear.x)
//   Right stick X (axis 2) : turn left / right     (angular.z)
//   D-pad       up/down     : discrete forward/back
//   D-pad       left/right  : discrete turn
//   L1 / R1 buttons         : discrete turn left / right
//   Y / A buttons           : increase / decrease linear speed
//   B / X buttons           : increase / decrease angular speed
//   L2 + R2 (together)      : emergency stop
//
// Safety: auto-stop if no /joy message arrives within input_timeout seconds.
// ============================================================================

class GamepadTeleop : public rclcpp::Node
{
public:
    GamepadTeleop() : Node("diff_drive_gamepad_teleop")
    {
        velocity_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);

        safety_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&GamepadTeleop::safetyTimerCallback, this));

        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "/joy", 10,
            std::bind(&GamepadTeleop::joyCallback, this, std::placeholders::_1));

        // ── Speed / behaviour parameters ────────────────────────────────────
        this->declare_parameter("linear_velocity", 0.1);   // m/s   (max)
        this->declare_parameter("angular_velocity", 0.1);  // rad/s (max)
        this->declare_parameter("deadzone", 0.12);
        this->declare_parameter("velocity_step", 0.05);
        this->declare_parameter("input_timeout", 0.5);     // s, auto-stop
        this->declare_parameter("max_linear_velocity", 1.5);
        this->declare_parameter("max_angular_velocity", 3.0);

        // ── Axis mappings (DragonRise TGZ 0079:181c, verified via jstest) ───
        this->declare_parameter("linear_axis", 1);          // Y      left stick Y
        this->declare_parameter("angular_axis", 2);         // Z      right stick X
        this->declare_parameter("invert_linear", false);    // up = forward
        this->declare_parameter("invert_angular", false);   // left = +z (CCW)
        this->declare_parameter("dpad_vertical_axis", 7);   // Hat0Y  D-pad up/down
        this->declare_parameter("dpad_horizontal_axis", 6); // Hat0X  D-pad left/right

        // ── Button mappings (DragonRise TGZ, verified via jstest) ───────────
        this->declare_parameter("button_a", 0);   // BtnA  decrease linear vel
        this->declare_parameter("button_b", 1);   // BtnB  increase angular vel
        this->declare_parameter("button_x", 3);   // BtnX  decrease angular vel
        this->declare_parameter("button_y", 4);   // BtnY  increase linear vel
        this->declare_parameter("button_turn_left", 6);   // BtnTL  (L1)
        this->declare_parameter("button_turn_right", 7);  // BtnTR  (R1)
        this->declare_parameter("button_estop_l", 8);     // BtnTL2 (L2, digital)
        this->declare_parameter("button_estop_r", 9);     // BtnTR2 (R2, digital)

        // ── Fetch ───────────────────────────────────────────────────────────
        linear_velocity_     = this->get_parameter("linear_velocity").as_double();
        angular_velocity_    = this->get_parameter("angular_velocity").as_double();
        deadzone_            = this->get_parameter("deadzone").as_double();
        velocity_step_       = this->get_parameter("velocity_step").as_double();
        input_timeout_       = this->get_parameter("input_timeout").as_double();
        max_linear_velocity_  = this->get_parameter("max_linear_velocity").as_double();
        max_angular_velocity_ = this->get_parameter("max_angular_velocity").as_double();

        linear_axis_         = this->get_parameter("linear_axis").as_int();
        angular_axis_        = this->get_parameter("angular_axis").as_int();
        invert_linear_       = this->get_parameter("invert_linear").as_bool();
        invert_angular_      = this->get_parameter("invert_angular").as_bool();
        dpad_vertical_axis_   = this->get_parameter("dpad_vertical_axis").as_int();
        dpad_horizontal_axis_ = this->get_parameter("dpad_horizontal_axis").as_int();

        button_a_ = this->get_parameter("button_a").as_int();
        button_b_ = this->get_parameter("button_b").as_int();
        button_x_ = this->get_parameter("button_x").as_int();
        button_y_ = this->get_parameter("button_y").as_int();
        button_turn_left_  = this->get_parameter("button_turn_left").as_int();
        button_turn_right_ = this->get_parameter("button_turn_right").as_int();
        button_estop_l_ = this->get_parameter("button_estop_l").as_int();
        button_estop_r_ = this->get_parameter("button_estop_r").as_int();

        RCLCPP_INFO(this->get_logger(), "Differential-drive Gamepad Teleop started");
        RCLCPP_INFO(this->get_logger(), "  /joy -> /cmd_vel");
        RCLCPP_INFO(this->get_logger(), "  Linear: %.2f m/s   Angular: %.2f rad/s",
                    linear_velocity_, angular_velocity_);
        RCLCPP_INFO(this->get_logger(), "  Left stick Y = drive, Right stick X = turn");
        RCLCPP_INFO(this->get_logger(), "  D-pad = discrete drive/turn, L1/R1 = turn");
        RCLCPP_INFO(this->get_logger(), "  Y/A = +/- linear, B/X = +/- angular");
        RCLCPP_INFO(this->get_logger(), "  L2+R2 = emergency stop");
        RCLCPP_INFO(this->get_logger(), "  Auto-stop after %.1fs of no input", input_timeout_);

        last_input_time_ = this->now();
        last_warning_time_ = 0.0;
    }

private:
    // Read an axis safely, returning 0.0 if the index is out of range.
    double axis(const sensor_msgs::msg::Joy::SharedPtr & msg, int idx) const
    {
        if (idx < 0 || idx >= static_cast<int>(msg->axes.size())) return 0.0;
        return msg->axes[idx];
    }

    // Read a button safely, returning false if the index is out of range.
    bool button(const sensor_msgs::msg::Joy::SharedPtr & msg, int idx) const
    {
        if (idx < 0 || idx >= static_cast<int>(msg->buttons.size())) return false;
        return msg->buttons[idx] != 0;
    }

    void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        last_input_time_ = this->now();

        geometry_msgs::msg::Twist twist;  // all fields default to 0

        // ── Emergency stop: L2 + R2 held together ───────────────────────────
        if (button(msg, button_estop_l_) && button(msg, button_estop_r_)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                 "Emergency stop active (L2+R2)");
            velocity_pub_->publish(twist);  // zeros
            return;
        }

        // ── Velocity trim buttons (edge-triggered) ──────────────────────────
        handleVelocityButtons(msg);

        bool discrete = false;

        // ── D-pad: discrete drive / turn ────────────────────────────────────
        double dpad_v = axis(msg, dpad_vertical_axis_);
        if (dpad_v > 0.5)       { twist.linear.x =  linear_velocity_; discrete = true; }
        else if (dpad_v < -0.5) { twist.linear.x = -linear_velocity_; discrete = true; }

        double dpad_h = axis(msg, dpad_horizontal_axis_);
        if (dpad_h > 0.5)       { twist.angular.z =  angular_velocity_; discrete = true; }
        else if (dpad_h < -0.5) { twist.angular.z = -angular_velocity_; discrete = true; }

        // ── L1 / R1: discrete turn ──────────────────────────────────────────
        if (button(msg, button_turn_left_))  { twist.angular.z =  angular_velocity_; discrete = true; }
        if (button(msg, button_turn_right_)) { twist.angular.z = -angular_velocity_; discrete = true; }

        // ── Analog sticks (only when no discrete input is active) ───────────
        if (!discrete) {
            double drive = axis(msg, linear_axis_);   // left stick Y
            double turn  = axis(msg, angular_axis_);  // right stick X

            if (invert_linear_)  drive = -drive;
            if (invert_angular_) turn  = -turn;

            if (std::abs(drive) > deadzone_) twist.linear.x  = linear_velocity_  * drive;
            if (std::abs(turn)  > deadzone_) twist.angular.z = angular_velocity_ * turn;
        }

        velocity_pub_->publish(twist);
    }

    void handleVelocityButtons(const sensor_msgs::msg::Joy::SharedPtr & msg)
    {
        // Y: increase linear
        bool y = button(msg, button_y_);
        if (y && !prev_button_y_) {
            linear_velocity_ = std::min(max_linear_velocity_, linear_velocity_ + velocity_step_);
            RCLCPP_INFO(this->get_logger(), "Linear velocity: %.2f m/s", linear_velocity_);
        }
        prev_button_y_ = y;

        // A: decrease linear
        bool a = button(msg, button_a_);
        if (a && !prev_button_a_) {
            linear_velocity_ = std::max(0.0, linear_velocity_ - velocity_step_);
            RCLCPP_INFO(this->get_logger(), "Linear velocity: %.2f m/s", linear_velocity_);
        }
        prev_button_a_ = a;

        // B: increase angular
        bool b = button(msg, button_b_);
        if (b && !prev_button_b_) {
            angular_velocity_ = std::min(max_angular_velocity_, angular_velocity_ + velocity_step_);
            RCLCPP_INFO(this->get_logger(), "Angular velocity: %.2f rad/s", angular_velocity_);
        }
        prev_button_b_ = b;

        // X: decrease angular
        bool x = button(msg, button_x_);
        if (x && !prev_button_x_) {
            angular_velocity_ = std::max(0.0, angular_velocity_ - velocity_step_);
            RCLCPP_INFO(this->get_logger(), "Angular velocity: %.2f rad/s", angular_velocity_);
        }
        prev_button_x_ = x;
    }

    void safetyTimerCallback()
    {
        double dt = (this->now() - last_input_time_).seconds();
        if (dt > input_timeout_) {
            velocity_pub_->publish(geometry_msgs::msg::Twist{});  // zeros
            if (dt - last_warning_time_ > 2.0) {
                RCLCPP_WARN(this->get_logger(),
                            "Safety timeout: no joystick input for %.1fs, stopping robot", dt);
                last_warning_time_ = dt;
            }
        }
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::TimerBase::SharedPtr safety_timer_;

    double linear_velocity_, angular_velocity_;
    double deadzone_, velocity_step_, input_timeout_;
    double max_linear_velocity_, max_angular_velocity_;

    int linear_axis_, angular_axis_;
    bool invert_linear_, invert_angular_;
    int dpad_vertical_axis_, dpad_horizontal_axis_;
    int button_a_, button_b_, button_x_, button_y_;
    int button_turn_left_, button_turn_right_;
    int button_estop_l_, button_estop_r_;

    bool prev_button_a_ = false;
    bool prev_button_b_ = false;
    bool prev_button_x_ = false;
    bool prev_button_y_ = false;

    rclcpp::Time last_input_time_;
    double last_warning_time_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GamepadTeleop>());
    rclcpp::shutdown();
    return 0;
}
