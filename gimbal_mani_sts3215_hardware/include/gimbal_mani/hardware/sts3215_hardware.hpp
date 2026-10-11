#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/node.hpp>
#include <std_msgs/msg/bool.hpp>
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
    bool load_hardware_parameters();
    bool load_joint_calibrations();
    bool read_all_positions(bool initialize_commands);
    bool disable_all_torque();
    void publish_ready(bool ready);

    std::string port_;
    int baudrate_{1000000};
    int timeout_ms_{30};
    bool calibrated_{false};

    std::vector<JointCalibration> calibrations_;
    std::vector<JointCalibration> feedback_calibrations_;
    std::vector<int> initial_return_ticks_;
    std::vector<bool> initial_return_allowed_;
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
};

}
