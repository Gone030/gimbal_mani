#include "gimbal_mani/hardware/sts3215_hardware.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <set>
#include <sstream>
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
constexpr std::size_t kArmJointCount = 6;
constexpr std::uint16_t kStartupHoldSpeed = 80;
constexpr std::uint8_t kStartupHoldAcceleration = 5;
constexpr auto kStartupDriveWindow = std::chrono::seconds(5);
constexpr std::size_t kStartupDriveSamples = 512;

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

    if (info_.joints.size() != kArmJointCount)
    {
        RCLCPP_ERROR(kLogger, "STS3215 ARM은 정확히 6개 관절이 필요함: 현재 %zu개", info_.joints.size());
        return hardware_interface::CallbackReturn::ERROR;
    }

    if (rclcpp::ok())
    {
        status_node_ = std::make_shared<rclcpp::Node>("sts3215_hardware_status");
        ready_publisher_ = status_node_->create_publisher<std_msgs::msg::Bool>(
            "/real/arm/hardware_ready", rclcpp::QoS(1).reliable().transient_local());
        servo_ticks_publisher_ = status_node_->create_publisher<std_msgs::msg::String>(
            "/real/arm/servo_ticks", rclcpp::SensorDataQoS());
        servo_trace_publisher_ = status_node_->create_publisher<std_msgs::msg::String>(
            "/real/arm/servo_trace", rclcpp::SensorDataQoS());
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
    servo_register_samples_.resize(count);
    last_sent_ticks_.resize(count);
    const auto shoulder_rotation = std::find_if(
        info_.joints.begin(), info_.joints.end(),
        [](const auto &joint) { return joint.name == "Shoulder_Rotation"; });
    shoulder_rotation_index_ = static_cast<std::size_t>(
        shoulder_rotation - info_.joints.begin());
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
    position_profiles_.clear();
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
        if (joint.parameters.count("feedback_min_tick") &&
            (!parse_joint_value("feedback_min_tick", feedback.min_tick) ||
             feedback.min_tick < 0 || feedback.min_tick > calibration.min_tick ||
             (calibration.min_tick > calibration.max_tick && feedback.min_tick != calibration.min_tick)))
        {
            RCLCPP_ERROR(kLogger, "관절 '%s'의 측정 하한이 유효하지 않음", joint.name.c_str());
            return false;
        }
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

        int speed = kStartupHoldSpeed;
        int acceleration = kStartupHoldAcceleration;
        if ((joint.parameters.count("motion_speed") && !parse_joint_value("motion_speed", speed)) ||
            speed < 1 || speed > 3400)
        {
            RCLCPP_ERROR(kLogger, "관절 '%s'의 motion_speed는 1~3400 정수여야 함", joint.name.c_str());
            return false;
        }
        if ((joint.parameters.count("motion_acceleration") &&
             !parse_joint_value("motion_acceleration", acceleration)) ||
            acceleration < 1 || acceleration > 254)
        {
            RCLCPP_ERROR(kLogger, "관절 '%s'의 motion_acceleration은 1~254 정수여야 함", joint.name.c_str());
            return false;
        }
        position_profiles_.push_back({
            static_cast<std::uint16_t>(speed), static_cast<std::uint8_t>(acceleration)});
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
    reset_diagnostics();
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
    if (fault_latched_ || !bus_.is_open())
    {
        return hardware_interface::CallbackReturn::FAILURE;
    }

    reset_diagnostics();
    // 토크를 끈 상태에서 현재 위치 유지 목표와 구동 설정을 함께 기록하고 확인한다.
    if (!read_all_positions(true) || !disable_all_torque() || !read_all_positions(true))
        return hardware_interface::CallbackReturn::FAILURE;
    std::string error;
    std::vector<std::uint16_t> verified_holds;
    verified_holds.reserve(calibrations_.size());
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        const auto &calibration = calibrations_[i];
        const auto &profile = position_profiles_[i];
        const int measured = raw_position_ticks_[i];
        const int hold = tick_in_range(measured, calibration)
            ? measured : std::clamp(measured, calibration.min_tick, calibration.max_tick);
        if (!bus_.write_position_profile_verified(
                static_cast<std::uint8_t>(calibration.servo_id), hold,
                profile.speed, profile.acceleration, error))
        {
            RCLCPP_ERROR(kLogger, "ID %d 초기 위치 확인 실패: %s",
                calibration.servo_id, error.c_str());
            disable_all_torque();
            return hardware_interface::CallbackReturn::FAILURE;
        }
        verified_holds.push_back(hold);
    }
    if (!enable_all_torque(verified_holds))
    {
        disable_all_torque();
        return hardware_interface::CallbackReturn::FAILURE;
    }
    initial_return_ticks_.assign(raw_position_ticks_.begin(), raw_position_ticks_.end());
    initial_return_allowed_.clear();
    feedback_hold_ticks_.assign(calibrations_.size(), -1);
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
        initial_return_allowed_.push_back(!tick_in_range(raw_position_ticks_[i], calibrations_[i]));
    if (!read_all_positions(false))
    {
        disable_all_torque();
        return hardware_interface::CallbackReturn::FAILURE;
    }
    previous_position_states_ = position_states_;
    std::fill(velocity_states_.begin(), velocity_states_.end(), 0.0);
    active_ = true;
    publish_ready(true);
    RCLCPP_INFO(kLogger, "STS3215 ARM 토크 활성화 완료");
    return hardware_interface::CallbackReturn::SUCCESS;
}

bool Sts3215Hardware::enable_all_torque(const std::vector<std::uint16_t> &verified_holds)
{
    std::string error;
    startup_drive_until_ = Clock::now() + kStartupDriveWindow;
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        const auto &calibration = calibrations_[i];
        const auto &profile = position_profiles_[i];
        const auto id = static_cast<std::uint8_t>(calibration.servo_id);
        if (status_node_ && !rclcpp::ok())
            return false;

        // 다른 축의 기록·확인 동안 위치가 달라졌을 수 있으므로 토크를 켜기 직전에 읽는다.
        std::uint16_t measured = 0;
        if (!bus_.read_position(id, measured, error))
        {
            RCLCPP_ERROR(kLogger, "ID %d 토크 활성화 직전 위치 읽기 실패: %s",
                calibration.servo_id, error.c_str());
            return false;
        }
        if (!tick_in_range(measured, feedback_calibrations_[i]))
        {
            RCLCPP_ERROR(kLogger, "ID %d 토크 활성화 직전 위치 %u가 측정 범위 밖임",
                calibration.servo_id, static_cast<unsigned>(measured));
            return false;
        }
        const int hold = tick_in_range(measured, calibration)
            ? measured : std::clamp(static_cast<int>(measured), calibration.min_tick, calibration.max_tick);
        if (hold != verified_holds[i] && !bus_.write_position_profile_verified(
                id, hold, profile.speed, profile.acceleration, error))
        {
            RCLCPP_ERROR(kLogger, "ID %d 최신 유지 목표 확인 실패: %s",
                calibration.servo_id, error.c_str());
            return false;
        }
        const auto torque_at = Clock::now();
        if (!bus_.write_torque(id, true, error))
        {
            RCLCPP_ERROR(kLogger, "서보 ID %d 토크 활성화 실패: %s", calibration.servo_id, error.c_str());
            return false;
        }
        raw_position_ticks_[i] = measured;
        position_commands_[i] = ticks_to_radians(hold, calibration);
        last_sent_ticks_[i] = hold;
        if (id == 2 || id == 6)
        {
            startup_torque_at_[i] = torque_at;
            Sts3215Bus::DriveFeedback feedback{};
            if (bus_.read_drive_feedback(id, feedback, error))
                record_startup_drive(i, feedback);
            else
                RCLCPP_WARN(kLogger, "ID %d 토크 활성화 직후 진단 읽기 실패: %s",
                    calibration.servo_id, error.c_str());
        }
        RCLCPP_INFO(kLogger, "ID %d 토크 활성화: 직전 위치 %u틱, 유지 목표 %d틱",
            calibration.servo_id, static_cast<unsigned>(measured), hold);
    }
    return true;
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

bool Sts3215Hardware::read_raw_positions(std::vector<std::uint16_t> &ticks)
{
    ticks.resize(calibrations_.size());
    shoulder_rotation_drive_.reset();
    if (startup_drive_until_ != Clock::time_point{} && Clock::now() >= startup_drive_until_)
        startup_drive_until_ = {};
    const bool trace_drive = active_ && servo_trace_publisher_ && rclcpp::ok() &&
        servo_trace_publisher_->get_subscription_count() != 0;
    std::string error;
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        const auto id = static_cast<std::uint8_t>(calibrations_[i].servo_id);
        const bool read_drive = trace_drive && i == shoulder_rotation_index_;
        const bool startup_drive = startup_drive_until_ != Clock::time_point{} &&
            startup_torque_at_[i] != Clock::time_point{};
        bool success;
        if (read_drive)
        {
            // 위치만 읽던 요청을 구동 상태 블록 읽기로 바꿔 같은 응답에서 위치도 가져온다.
            Sts3215Bus::DriveFeedback feedback{};
            success = bus_.read_drive_feedback(id, feedback, error);
            if (success)
            {
                ticks[i] = feedback.position;
                shoulder_rotation_drive_ = feedback;
            }
        }
        else if (startup_drive)
        {
            Sts3215Bus::DriveFeedback feedback{};
            success = bus_.read_drive_feedback(id, feedback, error);
            if (success)
            {
                ticks[i] = feedback.position;
                record_startup_drive(i, feedback);
            }
            else
            {
                // 진단 블록 조회 실패 시 기존 위치 조회로 안전 범위를 확인한다.
                success = bus_.read_position(id, ticks[i], error);
            }
        }
        else
        {
            success = bus_.read_position(id, ticks[i], error);
        }
        if (!success)
        {
            RCLCPP_ERROR(
                kLogger,
                "서보 ID %d %s 읽기 실패: %s",
                calibrations_[i].servo_id, read_drive ? "구동 상태" : "위치",
                error.c_str());
            return false;
        }
        if (ticks[i] > 4095)
        {
            RCLCPP_ERROR(kLogger, "서보 ID %d의 원시 위치 %d가 유효하지 않음",
                calibrations_[i].servo_id, ticks[i]);
            return false;
        }
    }
    return true;
}

bool Sts3215Hardware::read_all_positions(bool initialize_commands)
{
    std::vector<double> next_positions(position_states_.size());
    std::vector<std::uint16_t> next_ticks;
    if (!read_raw_positions(next_ticks))
        return false;
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        const auto tick = next_ticks[i];
        if (!tick_in_range(tick, feedback_calibrations_[i]))
        {
            RCLCPP_ERROR(
                kLogger,
                "서보 ID %d 위치 %d가 측정 범위 [%d, %d] 밖임",
                calibrations_[i].servo_id,
                tick,
                feedback_calibrations_[i].min_tick,
                feedback_calibrations_[i].max_tick);
            publish_servo_ticks(next_ticks, "feedback_fault");
            publish_servo_trace(next_ticks, "feedback_fault", -1, -1);
            return false;
        }
        next_positions[i] = ticks_to_radians(static_cast<int>(tick), feedback_calibrations_[i]);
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
    if (!active_)
        update_servo_diagnostics();
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type Sts3215Hardware::write(
    const rclcpp::Time &,
    const rclcpp::Duration &period)
{
    if (!active_)
    {
        return fault_latched_ ? hardware_interface::return_type::ERROR
                              : hardware_interface::return_type::OK;
    }

    std::vector<std::pair<std::uint8_t, std::uint16_t>> positions;
    positions.reserve(calibrations_.size());
    std::array<std::uint16_t, kArmJointCount> validated_ticks{};
    for (std::size_t i = 0; i < calibrations_.size(); ++i)
    {
        const auto &calibration = calibrations_[i];
        const auto &feedback = feedback_calibrations_[i];
        const auto command = position_commands_[i];
        const int measured = raw_position_ticks_[i];
        int &feedback_hold = feedback_hold_ticks_[i];
        auto tick = radians_to_ticks(command, calibration);
        if (tick)
        {
            initial_return_allowed_[i] = false;
            feedback_hold = -1;
        }
        else if (!tick_in_range(measured, calibration) && command == position_states_[i])
        {
            // 제어기가 현재 측정값을 정지 목표로 잡으면 실제 명령은 경계 안으로 제한한다.
            feedback_hold = measured;
            tick = std::clamp(feedback_hold, calibration.min_tick, calibration.max_tick);
        }
        else if (feedback_hold >= 0 && command == ticks_to_radians(feedback_hold, feedback))
        {
            // 제어기가 동일한 정지 목표를 유지하는 동안 경계 틱을 목표로 유지한다.
            tick = std::clamp(feedback_hold, calibration.min_tick, calibration.max_tick);
        }
        else if (initial_return_allowed_[i])
        {
            // 명령 경계 밖에서 시작할 때는 초기 유지와 경계 쪽 복귀만 허용한다.
            const auto measured_tick = radians_to_ticks(command, feedback);
            const int last_tick = initial_return_ticks_[i];
            if (measured_tick &&
                ((last_tick > calibration.max_tick && *measured_tick > calibration.max_tick &&
                  *measured_tick <= last_tick) ||
                 (last_tick < calibration.min_tick && *measured_tick < calibration.min_tick &&
                  *measured_tick >= last_tick)))
            {
                tick = std::clamp(*measured_tick, calibration.min_tick, calibration.max_tick);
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
        validated_ticks[i] = static_cast<std::uint16_t>(*tick);
        if (validated_ticks[i] != last_sent_ticks_[i])
        {
            positions.emplace_back(static_cast<std::uint8_t>(calibration.servo_id), validated_ticks[i]);
        }
    }

    if (positions.empty())
    {
        publish_servo_trace(raw_position_ticks_, "hold", -1, period.nanoseconds() / 1000);
        update_servo_diagnostics();
        return hardware_interface::return_type::OK;
    }

    std::string error;
    if (!bus_.sync_write_positions(positions, error))
    {
        RCLCPP_ERROR(kLogger, "STS3215 동기 위치 명령 실패: %s", error.c_str());
        fault_latched_ = true;
        disable_all_torque();
        return hardware_interface::return_type::ERROR;
    }
    const auto sent_at = Clock::now();
    const auto interval_us = write_sequence_ == 0 ? -1 :
        std::chrono::duration_cast<std::chrono::microseconds>(sent_at - last_sync_write_at_).count();
    last_sync_write_at_ = sent_at;
    ++write_sequence_;
    std::copy(validated_ticks.begin(), validated_ticks.end(), last_sent_ticks_.begin());
    publish_servo_trace(raw_position_ticks_, "write", interval_us, period.nanoseconds() / 1000);

    // 위치 명령이 전송된 다음 한 개의 진단 응답만 읽는다.
    update_servo_diagnostics();
    return hardware_interface::return_type::OK;
}

bool Sts3215Hardware::disable_all_torque()
{
    active_ = false;
    publish_ready(false);
    if (!bus_.is_open())
    {
        flush_startup_drive();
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
    flush_startup_drive();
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

void Sts3215Hardware::reset_diagnostics()
{
    startup_drive_samples_.clear();
    startup_drive_samples_.reserve(kStartupDriveSamples);
    startup_torque_at_.assign(calibrations_.size(), Clock::time_point{});
    startup_drive_until_ = {};
    std::fill(servo_register_samples_.begin(), servo_register_samples_.end(), ServoRegisterSample{});
    shoulder_rotation_drive_.reset();
    next_diagnostic_read_ = 0;
    next_servo_ticks_publish_ = {};
    diagnostic_error_.clear();
    previous_diagnostic_us_ = 0;
    last_sync_write_at_ = {};
    write_sequence_ = 0;
}

void Sts3215Hardware::record_startup_drive(
    std::size_t index, const Sts3215Bus::DriveFeedback &feedback)
{
    if (startup_drive_samples_.size() >= kStartupDriveSamples)
        return;
    const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        Clock::now() - startup_torque_at_[index]).count();
    startup_drive_samples_.push_back({
        calibrations_[index].servo_id, elapsed, write_sequence_, last_sent_ticks_[index], feedback});
}

void Sts3215Hardware::flush_startup_drive()
{
    startup_drive_until_ = {};
    for (const auto &sample : startup_drive_samples_)
    {
        const auto &drive = sample.feedback;
        RCLCPP_INFO(kLogger,
            "startup_drive id=%d since_torque_us=%lld write_seq=%llu sent_tick=%u "
            "current_tick=%u internal_target_tick=%u speed_raw=%d pwm_permille=%d "
            "current_raw=%d voltage_raw=%u moving=%d status=%u",
            sample.id, static_cast<long long>(sample.since_torque_us),
            static_cast<unsigned long long>(sample.write_seq),
            static_cast<unsigned>(sample.sent_tick), static_cast<unsigned>(drive.position),
            static_cast<unsigned>(drive.internal_target), drive.speed, drive.output_pwm, drive.current,
            static_cast<unsigned>(drive.voltage), drive.moving ? 1 : 0,
            static_cast<unsigned>(drive.status));
    }
    startup_drive_samples_.clear();
}

void Sts3215Hardware::update_servo_diagnostics()
{
    previous_diagnostic_us_ = 0;
    if (!servo_ticks_publisher_ || !rclcpp::ok() ||
        servo_ticks_publisher_->get_subscription_count() == 0)
        return;

    const auto started_at = Clock::now();
    const std::size_t joint_count = calibrations_.size();
    // 각 축의 토크·목표와 전류를 포함한 구동 상태를 주기당 한 건씩 읽는다.
    const auto slot_count = joint_count * 2;
    const std::size_t slot = next_diagnostic_read_;
    next_diagnostic_read_ = (slot + 1) % slot_count;
    const bool read_drive = slot >= joint_count;
    const std::size_t index = slot % joint_count;
    const auto id = static_cast<std::uint8_t>(calibrations_[index].servo_id);
    auto &sample = servo_register_samples_[index];
    std::string error;
    const bool success = read_drive ? bus_.read_drive_feedback(id, sample.drive, error) :
        bus_.read_goal_and_torque(id, sample.goal_tick, sample.torque_enabled, error);
    const auto sampled_at = Clock::now();
    previous_diagnostic_us_ =
        std::chrono::duration_cast<std::chrono::microseconds>(sampled_at - started_at).count();
    if (success)
    {
        auto &sample_time = read_drive ? sample.drive_sampled_at : sample.sampled_at;
        sample_time = sampled_at;
    }
    else
    {
        diagnostic_error_ = (read_drive ? "drive_read_error ID=" : "register_read_error ID=") +
            std::to_string(id) + " " + error;
    }
    if (sampled_at >= next_servo_ticks_publish_)
    {
        next_servo_ticks_publish_ = sampled_at + std::chrono::milliseconds(100);
        publish_servo_ticks(raw_position_ticks_, "control");
        diagnostic_error_.clear();
    }
}

void Sts3215Hardware::publish_servo_ticks(
    const std::vector<std::uint16_t> &ticks, const char *phase)
{
    if (!servo_ticks_publisher_ || !rclcpp::ok() ||
        servo_ticks_publisher_->get_subscription_count() == 0)
        return;

    const auto observed_at = Clock::now();
    std::ostringstream output;
    output << "time_ns=" << status_node_->now().nanoseconds() << " phase=" << phase;
    if (!diagnostic_error_.empty())
        output << "\n" << diagnostic_error_;
    for (std::size_t i = 0; i < ticks.size(); ++i)
    {
        output << "\nID " << calibrations_[i].servo_id << " " << info_.joints[i].name
               << " current_tick=" << ticks[i];
        const auto &sample = servo_register_samples_[i];
        if (sample.sampled_at == Clock::time_point{})
        {
            output << " goal_tick=unknown torque=unknown";
        }
        else
        {
            const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                observed_at - sample.sampled_at).count();
            output << " goal_tick=" << sample.goal_tick
                   << " torque=" << (sample.torque_enabled ? "ON" : "OFF")
                   << " last_register_sample_age_ms=" << age;
        }
        if (sample.drive_sampled_at != Clock::time_point{})
        {
            const auto &drive = sample.drive;
            const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                observed_at - sample.drive_sampled_at).count();
            output << " drive_position_tick=" << drive.position
                   << " internal_target_tick=" << drive.internal_target
                   << " speed_raw=" << drive.speed
                   << " output_pwm_permille=" << drive.output_pwm
                   << " current_ma=" << drive.current * 6.5
                   << " voltage_v=" << drive.voltage / 10.0
                   << " moving=" << (drive.moving ? "yes" : "no")
                   << " servo_status=" << static_cast<unsigned>(drive.status)
                   << " drive_sample_age_ms=" << age;
        }
        if (active_ || write_sequence_ != 0)
            output << " sent_tick=" << last_sent_ticks_[i];
    }

    std_msgs::msg::String message;
    message.data = output.str();
    servo_ticks_publisher_->publish(message);
}

void Sts3215Hardware::publish_servo_trace(
    const std::vector<std::uint16_t> &ticks, const char *phase,
    std::int64_t write_interval_us, std::int64_t control_period_us)
{
    if (!servo_trace_publisher_ || !rclcpp::ok() ||
        servo_trace_publisher_->get_subscription_count() == 0)
        return;

    const auto last_write_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        last_sync_write_at_.time_since_epoch()).count();
    const auto sample_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count();
    std::ostringstream output;
    output << "time_ns=" << status_node_->now().nanoseconds() << " phase=" << phase
           << " sample_steady_ns=" << sample_ns
           << " write_seq=" << write_sequence_ << " write_steady_ns=" << last_write_ns
           << " write_interval_us=" << write_interval_us << " control_period_us=" << control_period_us
           << " prev_diag_us=" << previous_diagnostic_us_;
    for (std::size_t i = 0; i < ticks.size(); ++i)
    {
        const int id = calibrations_[i].servo_id;
        output << " id" << id << "_current_tick=" << ticks[i]
               << " id" << id << "_sent_tick=";
        if (!active_ && write_sequence_ == 0)
            output << "unknown";
        else
            output << last_sent_ticks_[i];
    }
    if (shoulder_rotation_drive_)
    {
        const auto &drive = *shoulder_rotation_drive_;
        const auto &profile = position_profiles_[shoulder_rotation_index_];
        const auto key = " id" + std::to_string(calibrations_[shoulder_rotation_index_].servo_id);
        output << key << "_profile_speed=" << profile.speed
               << key << "_profile_acceleration=" << static_cast<unsigned>(profile.acceleration)
               << key << "_internal_target_tick=" << drive.internal_target
               << key << "_speed_raw=" << drive.speed
               << key << "_output_pwm_permille=" << drive.output_pwm
               << key << "_voltage_v=" << drive.voltage * 0.1
               << key << "_current_ma=" << drive.current * 6.5
               << key << "_moving=" << (drive.moving ? 1 : 0)
               << key << "_servo_status=" << static_cast<unsigned>(drive.status);
    }
    std_msgs::msg::String message;
    message.data = output.str();
    servo_trace_publisher_->publish(message);
}

}

PLUGINLIB_EXPORT_CLASS(
    gimbal_mani::hardware::Sts3215Hardware,
    hardware_interface::SystemInterface)
