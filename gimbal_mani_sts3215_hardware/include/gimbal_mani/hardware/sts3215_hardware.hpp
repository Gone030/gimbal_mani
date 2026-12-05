#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/node.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "gimbal_mani/hardware/sts3215_bus.hpp"
#include "gimbal_mani/hardware/sts3215_conversion.hpp"

namespace gimbal_mani::hardware
{

class Sts3215Hardware final : public hardware_interface::SystemInterface
{
public:
    ~Sts3215Hardware() override;
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo &info) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State &previous_state) override;
    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State &previous_state) override;
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &previous_state) override;
    hardware_interface::CallbackReturn on_shutdown(
        const rclcpp_lifecycle::State &previous_state) override;
    hardware_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::return_type read(
        const rclcpp::Time &time,
        const rclcpp::Duration &period) override;
    hardware_interface::return_type write(
        const rclcpp::Time &time,
        const rclcpp::Duration &period) override;

private:
    using Clock = std::chrono::steady_clock;

    struct PositionProfile
    {
        std::uint16_t speed;
        std::uint8_t acceleration;
    };

    struct ServoRegisterSample
    {
        std::uint16_t goal_tick{0};
        bool torque_enabled{false};
        Clock::time_point sampled_at{};
        Sts3215Bus::DriveFeedback drive{};
        Clock::time_point drive_sampled_at{};
    };

    struct StartupDriveSample
    {
        int id;
        std::int64_t since_torque_us;
        std::uint64_t write_seq;
        std::uint16_t sent_tick;
        Sts3215Bus::DriveFeedback feedback;
    };

    bool load_hardware_parameters();
    bool load_joint_calibrations();
    bool read_raw_positions(std::vector<std::uint16_t> &ticks);
    bool read_all_positions(bool initialize_commands);
    bool enable_all_torque(const std::vector<std::uint16_t> &verified_holds);
    bool disable_all_torque();
    void publish_ready(bool ready);
    void reset_diagnostics();
    void record_startup_drive(std::size_t index, const Sts3215Bus::DriveFeedback &feedback);
    void flush_startup_drive();
    void update_servo_diagnostics();
    void publish_servo_ticks(const std::vector<std::uint16_t> &ticks, const char *phase);
    void publish_servo_trace(
        const std::vector<std::uint16_t> &ticks, const char *phase,
        std::int64_t write_interval_us, std::int64_t control_period_us);

    std::string port_;
    int baudrate_{1000000};
    int timeout_ms_{30};
    bool calibrated_{false};

    std::vector<JointCalibration> calibrations_;
    std::vector<JointCalibration> feedback_calibrations_;
    std::vector<PositionProfile> position_profiles_;
    std::vector<int> initial_return_ticks_;
    std::vector<bool> initial_return_allowed_;
    std::vector<int> feedback_hold_ticks_;
    std::vector<double> position_commands_;
    std::vector<double> position_states_;
    std::vector<double> velocity_states_;
    std::vector<double> previous_position_states_;
    std::vector<std::uint16_t> raw_position_ticks_;

    Sts3215Bus bus_;
    bool active_{false};
    bool fault_latched_{false};
    rclcpp::Node::SharedPtr status_node_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr servo_ticks_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr servo_trace_publisher_;
    std::vector<ServoRegisterSample> servo_register_samples_;
    std::vector<StartupDriveSample> startup_drive_samples_;
    std::vector<Clock::time_point> startup_torque_at_;
    Clock::time_point startup_drive_until_{};
    std::size_t shoulder_rotation_index_{0};
    std::optional<Sts3215Bus::DriveFeedback> shoulder_rotation_drive_;
    std::size_t next_diagnostic_read_{0};
    Clock::time_point next_servo_ticks_publish_{};
    std::string diagnostic_error_;
    std::int64_t previous_diagnostic_us_{0};
    std::vector<std::uint16_t> last_sent_ticks_;
    Clock::time_point last_sync_write_at_{};
    std::uint64_t write_sequence_{0};
};

}
