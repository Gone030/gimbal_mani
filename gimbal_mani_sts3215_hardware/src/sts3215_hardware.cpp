#include "gimbal_mani/hardware/sts3215_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <set>
#include <string>
#include <type_traits>
#include <utility>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace gimbal_mani::hardware
{
namespace
{

const auto kLogger = rclcpp::get_logger("Sts3215Hardware");

bool parse_bool(const std::string &value, bool &result)
{
    if (value == "true" || value == "True" || value == "1")
    {
        result = true;
        return true;
    }
    if (value == "false" || value == "False" || value == "0")
    {
        result = false;
        return true;
    }
    return false;
}

template<typename T>
bool parse_number(const std::string &value, T &result)
{
    try
    {
        if constexpr (std::is_same_v<T, int>)
        {
            std::size_t consumed = 0;
            const int parsed = std::stoi(value, &consumed);
            if (consumed != value.size())
            {
                return false;
            }
            result = parsed;
        }
        else
        {
            std::size_t consumed = 0;
            const double parsed = std::stod(value, &consumed);
            if (consumed != value.size() || !std::isfinite(parsed))
            {
                return false;
            }
            result = static_cast<T>(parsed);
        }
        return true;
    }
    catch (const std::exception &)
    {
        return false;
    }
}

bool has_interface(
    const std::vector<hardware_interface::InterfaceInfo> &interfaces,
    const std::string &name)
{
    return std::any_of(
        interfaces.begin(), interfaces.end(),
        [&name](const auto &interface) { return interface.name == name; });
}

}

Sts3215Hardware::~Sts3215Hardware()
{
    disable_all_torque();
}

hardware_interface::CallbackReturn Sts3215Hardware::on_init(
    const hardware_interface::HardwareInfo &info)
{
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (info_.joints.size() != 6)
    {
        RCLCPP_ERROR(kLogger, "STS3215 ARM은 정확히 6개 관절이 필요함: 현재 %zu개", info_.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (rclcpp::ok())
    {
        status_node_ = std::make_shared<rclcpp::Node>("sts3215_hardware_status");
        ready_publisher_ = status_node_->create_publisher<std_msgs::msg::Bool>(
            "/real/arm/hardware_ready", rclcpp::QoS(1).reliable().transient_local());
        publish_ready(false);
    }

    for (const auto &joint : info_.joints)
    {
        if (!has_interface(joint.command_interfaces, hardware_interface::HW_IF_POSITION) ||
            !has_interface(joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
            !has_interface(joint.state_interfaces, hardware_interface::HW_IF_VELOCITY))
        {
            RCLCPP_ERROR(
                kLogger,
                "관절 '%s'에 position 명령 및 position/velocity 상태 인터페이스가 필요함",
                joint.name.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
    }

    if (!load_hardware_parameters() || !load_joint_calibrations())
    {
        return hardware_interface::CallbackReturn::ERROR;
    }

    const std::size_t count = info_.joints.size();
    position_commands_.assign(count, std::numeric_limits<double>::quiet_NaN());
    position_states_.assign(count, std::numeric_limits<double>::quiet_NaN());
    velocity_states_.assign(count, 0.0);
    previous_position_states_ = position_states_;
    return hardware_interface::CallbackReturn::SUCCESS;
}

bool Sts3215Hardware::load_hardware_parameters()
{
    const auto find_parameter = [this](const std::string &name) -> const std::string *
    {
        const auto it = info_.hardware_parameters.find(name);
        return it == info_.hardware_parameters.end() ? nullptr : &it->second;
    };

    const auto *port = find_parameter("port");
    const auto *baudrate = find_parameter("baudrate");
    const auto *timeout = find_parameter("timeout_ms");
    const auto *calibrated = find_parameter("calibrated");
    if (!port || !baudrate || !timeout || !calibrated)
    {
        RCLCPP_ERROR(kLogger, "port, baudrate, timeout_ms, calibrated 하드웨어 파라미터가 필요함");
        return false;
    }

    port_ = *port;
    if (port_.empty() ||
        !parse_number(*baudrate, baudrate_) || baudrate_ <= 0 ||
        !parse_number(*timeout, timeout_ms_) || timeout_ms_ <= 0 ||
        !parse_bool(*calibrated, calibrated_))
    {
        RCLCPP_ERROR(kLogger, "STS3215 하드웨어 파라미터 형식이 올바르지 않음");
        return false;
    }
    return true;
}

bool Sts3215Hardware::load_joint_calibrations()
{
    calibrations_.clear();
    feedback_calibrations_.clear();
    calibrations_.reserve(info_.joints.size());
    std::set<int> used_ids;

    for (const auto &joint : info_.joints)
    {
        JointCalibration calibration;
        const auto parse_joint_value = [&joint](const std::string &name, auto &target)
        {
            const auto it = joint.parameters.find(name);
            return it != joint.parameters.end() && parse_number(it->second, target);
        };

        if (!parse_joint_value("id", calibration.servo_id) ||
            !parse_joint_value("home_tick", calibration.home_tick) ||
            !parse_joint_value("direction", calibration.direction) ||
            !parse_joint_value("min_tick", calibration.min_tick) ||
            !parse_joint_value("max_tick", calibration.max_tick) ||
            !parse_joint_value("ros_home", calibration.ros_home))
        {
            RCLCPP_ERROR(kLogger, "관절 '%s'의 보정 파라미터가 누락되었거나 잘못됨", joint.name.c_str());
            return false;
        }

        const bool valid =
            calibration.servo_id >= 1 && calibration.servo_id <= 253 &&
            used_ids.insert(calibration.servo_id).second &&
            (calibration.direction == 1 || calibration.direction == -1) &&
            std::isfinite(calibration.ros_home) &&
            tick_in_range(calibration.home_tick, calibration);
        if (!valid)
        {
            RCLCPP_ERROR(kLogger, "관절 '%s'의 ID, 방향 또는 tick 범위가 유효하지 않음", joint.name.c_str());
            return false;
        }
        calibrations_.push_back(calibration);
        auto feedback = calibration;
        if (joint.parameters.count("feedback_max_tick"))
        {
            if (!parse_joint_value("feedback_max_tick", feedback.max_tick) ||
                feedback.max_tick < calibration.max_tick || feedback.max_tick > 4095 ||
                (calibration.min_tick > calibration.max_tick && feedback.max_tick != calibration.max_tick))
            {
                RCLCPP_ERROR(kLogger, "관절 '%s'의 측정 상한이 유효하지 않음", joint.name.c_str());
                return false;
            }
        }
        feedback_calibrations_.push_back(feedback);
    }
    return true;
}

std::vector<hardware_interface::StateInterface> Sts3215Hardware::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> interfaces;
    interfaces.reserve(info_.joints.size() * 2U);
    for (std::size_t i = 0; i < info_.joints.size(); ++i)
    {
        interfaces.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &position_states_[i]);
        interfaces.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY,
            &velocity_states_[i]);
    }
    return interfaces;
}

std::vector<hardware_interface::CommandInterface> Sts3215Hardware::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> interfaces;
    interfaces.reserve(info_.joints.size());
    for (std::size_t i = 0; i < info_.joints.size(); ++i)
    {
        interfaces.emplace_back(
            info_.joints[i].name,
            hardware_interface::HW_IF_POSITION,
            &position_commands_[i]);
    }
    return interfaces;
}

hardware_interface::CallbackReturn Sts3215Hardware::on_configure(
    const rclcpp_lifecycle::State &)
{
    if (!calibrated_)
    {
        RCLCPP_ERROR(
            kLogger,
            "calibrated=false 상태에서는 실기체 하드웨어를 구성하지 않음. 관절별 실측값 입력 후 활성화할 것");
        return hardware_interface::CallbackReturn::FAILURE;
    }

    std::string error;
    if (!bus_.open(port_, baudrate_, timeout_ms_, error))
    {
        RCLCPP_ERROR(kLogger, "%s", error.c_str());
        return hardware_interface::CallbackReturn::FAILURE;
    }
    if (!read_all_positions(true))
    {
        bus_.close();
        return hardware_interface::CallbackReturn::FAILURE;
    }

    fault_latched_ = false;

    RCLCPP_INFO(kLogger, "STS3215 6축 연결 확인 완료: %s @ %d", port_.c_str(), baudrate_);
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sts3215Hardware::on_cleanup(
    const rclcpp_lifecycle::State &)
{
    disable_all_torque();
    bus_.close();
    active_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sts3215Hardware::on_activate(
    const rclcpp_lifecycle::State &)
{
    if (fault_latched_ || !bus_.is_open() || !read_all_positions(true))
    {
        return hardware_interface::CallbackReturn::FAILURE;
    }

    // 토크를 끈 상태에서 원시 현재 위치를 기록하고, 여섯 목표를 확인한 뒤에만 켠다.
    if (!disable_all_torque() || !read_all_positions(true))
        return hardware_interface::CallbackReturn::FAILURE;
    std::string error;
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        if (!bus_.write_goal_position_verified(
                static_cast<std::uint8_t>(calibrations_[i].servo_id),
                raw_position_ticks_[i], error))
        {
            RCLCPP_ERROR(kLogger, "ID %d 초기 위치 확인 실패: %s",
                calibrations_[i].servo_id, error.c_str());
            disable_all_torque();
            return hardware_interface::CallbackReturn::FAILURE;
        }
    }

    for (const auto &calibration : calibrations_)
    {
        if (!bus_.write_torque(
                static_cast<std::uint8_t>(calibration.servo_id), true, error))
        {
            RCLCPP_ERROR(kLogger, "서보 ID %d 토크 활성화 실패: %s", calibration.servo_id, error.c_str());
            disable_all_torque();
            return hardware_interface::CallbackReturn::FAILURE;
        }
    }
    active_ = true;
    initial_return_ticks_.assign(raw_position_ticks_.begin(), raw_position_ticks_.end());
    initial_return_allowed_.clear();
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
        initial_return_allowed_.push_back(!tick_in_range(raw_position_ticks_[i], calibrations_[i]));
    publish_ready(true);
    RCLCPP_INFO(kLogger, "STS3215 ARM 토크 활성화 완료");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sts3215Hardware::on_deactivate(
    const rclcpp_lifecycle::State &)
{
    disable_all_torque();
    active_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sts3215Hardware::on_shutdown(
    const rclcpp_lifecycle::State &)
{
    disable_all_torque();
    active_ = false;
    bus_.close();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Sts3215Hardware::on_error(
    const rclcpp_lifecycle::State &state)
{
    return on_shutdown(state);
}

bool Sts3215Hardware::read_all_positions(bool initialize_commands)
{
    std::vector<double> next_positions(position_states_.size());
    std::vector<std::uint16_t> next_ticks(position_states_.size());
    std::string error;
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        std::uint16_t tick = 0;
        if (!bus_.read_position(
                static_cast<std::uint8_t>(calibrations_[i].servo_id), tick, error))
        {
            RCLCPP_ERROR(
                kLogger,
                "서보 ID %d 위치 읽기 실패: %s",
                calibrations_[i].servo_id,
                error.c_str());
            return false;
        }
        if (!tick_in_range(static_cast<int>(tick), feedback_calibrations_[i]))
        {
            RCLCPP_ERROR(
                kLogger,
                "서보 ID %d 위치 %u가 보정 범위 [%d, %d] 밖임",
                calibrations_[i].servo_id,
                tick,
                calibrations_[i].min_tick,
                feedback_calibrations_[i].max_tick);
            return false;
        }
        next_positions[i] = ticks_to_radians(static_cast<int>(tick), feedback_calibrations_[i]);
        next_ticks[i] = tick;
    }

    previous_position_states_ = position_states_;
    position_states_ = next_positions;
    raw_position_ticks_ = next_ticks;
    if (initialize_commands)
    {
        position_commands_ = position_states_;
        previous_position_states_ = position_states_;
        std::fill(velocity_states_.begin(), velocity_states_.end(), 0.0);
    }
    return true;
}

hardware_interface::return_type Sts3215Hardware::read(
    const rclcpp::Time &,
    const rclcpp::Duration &period)
{
    if (fault_latched_)
    {
        publish_ready(false);
        return hardware_interface::return_type::ERROR;
    }
    if (!bus_.is_open() || !read_all_positions(false))
    {
        fault_latched_ = true;
        disable_all_torque();
        return hardware_interface::return_type::ERROR;
    }

    publish_ready(active_);
    const double seconds = period.seconds();
    if (seconds > 0.0 && std::isfinite(seconds))
    {
        for (std::size_t i = 0; i < position_states_.size(); ++i)
        {
            if (std::isfinite(previous_position_states_[i]))
            {
                velocity_states_[i] =
                    (position_states_[i] - previous_position_states_[i]) / seconds;
            }
        }
    }
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type Sts3215Hardware::write(
    const rclcpp::Time &,
    const rclcpp::Duration &)
{
    if (!active_)
    {
        return fault_latched_ ? hardware_interface::return_type::ERROR
                              : hardware_interface::return_type::OK;
    }

    std::vector<std::pair<std::uint8_t, std::uint16_t>> positions;
    positions.reserve(calibrations_.size());
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        auto tick = radians_to_ticks(position_commands_[i], calibrations_[i]);
        if (tick)
        {
            initial_return_allowed_[i] = false;
        }
        else if (initial_return_allowed_[i])
        {
            // 측정 오차로 상한 밖에서 시작할 때 현재 hold와 범위 안쪽 복귀만 허용한다.
            const auto measured_tick = radians_to_ticks(position_commands_[i], feedback_calibrations_[i]);
            if (measured_tick && *measured_tick <= initial_return_ticks_[i] &&
                *measured_tick > calibrations_[i].max_tick)
            {
                tick = measured_tick;
                initial_return_ticks_[i] = *measured_tick;
            }
        }
        if (!tick)
        {
            RCLCPP_ERROR(
                kLogger,
                "관절 '%s' 명령 %.6f rad가 보정 범위를 벗어나 전체 명령을 거부함",
                info_.joints[i].name.c_str(),
                position_commands_[i]);
            fault_latched_ = true;
            disable_all_torque();
            return hardware_interface::return_type::ERROR;
        }
        positions.emplace_back(
            static_cast<std::uint8_t>(calibrations_[i].servo_id),
            static_cast<std::uint16_t>(*tick));
    }

    std::string error;
    if (!bus_.sync_write_positions(positions, error))
    {
        RCLCPP_ERROR(kLogger, "STS3215 동기 위치 명령 실패: %s", error.c_str());
        fault_latched_ = true;
        disable_all_torque();
        return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
}

bool Sts3215Hardware::disable_all_torque()
{
    active_ = false;
    publish_ready(false);
    if (!bus_.is_open())
    {
        return true;
    }

    std::string error;
    bool success = true;
    for (const auto &calibration : calibrations_)
    {
        if (!bus_.write_torque(
                static_cast<std::uint8_t>(calibration.servo_id), false, error))
        {
            success = false;
            RCLCPP_ERROR(
                kLogger,
                "서보 ID %d 토크 해제 실패: %s",
                calibration.servo_id,
                error.c_str());
        }
    }
    return success;
}

void Sts3215Hardware::publish_ready(bool ready)
{
    if (ready_publisher_ && rclcpp::ok())
    {
        std_msgs::msg::Bool message;
        message.data = ready;
        ready_publisher_->publish(message);
    }
}

}

PLUGINLIB_EXPORT_CLASS(
    gimbal_mani::hardware::Sts3215Hardware,
    hardware_interface::SystemInterface)
