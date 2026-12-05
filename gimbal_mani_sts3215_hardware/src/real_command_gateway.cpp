#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

class RealCommandGateway final : public rclcpp::Node
{
public:
    RealCommandGateway()
        : Node("real_command_gateway")
    {
        command_input_topic_ = declare_parameter<std::string>(
            "command_input_topic", "/real/arm/trajectory_cmd");
        controller_output_topic_ = declare_parameter<std::string>(
            "controller_output_topic", "/real/arm_controller/joint_trajectory");
        heartbeat_topic_ = declare_parameter<std::string>(
            "heartbeat_topic", "/real/arm/heartbeat");
        joint_state_input_topic_ = declare_parameter<std::string>(
            "joint_state_input_topic", "/real/joint_state_broadcaster/joint_states");
        joint_state_output_topic_ = declare_parameter<std::string>(
            "joint_state_output_topic", "/real/joint_states");
        enable_service_ = declare_parameter<std::string>(
            "enable_service", "/real/arm/set_enabled");
        expected_joints_ = declare_parameter<std::vector<std::string>>(
            "expected_joints", std::vector<std::string>{});
        hold_minimums_ = declare_parameter<std::vector<double>>("hold_min_positions", std::vector<double>{});
        hold_maximums_ = declare_parameter<std::vector<double>>("hold_max_positions", std::vector<double>{});
        if (hold_minimums_.size() != expected_joints_.size() ||
            hold_maximums_.size() != expected_joints_.size())
            throw std::invalid_argument("정지 목표 제한이 누락되었거나 관절 수와 다름");
        for (std::size_t i = 0; i < expected_joints_.size(); ++i)
            if (!std::isfinite(hold_minimums_[i]) || !std::isfinite(hold_maximums_[i]) ||
                hold_minimums_[i] > hold_maximums_[i])
                throw std::invalid_argument("정지 목표 제한이 유효하지 않음");
        heartbeat_timeout_sec_ = declare_parameter<double>("heartbeat_timeout_sec", 0.5);
        hold_time_sec_ = declare_parameter<double>("hold_time_sec", 0.2);

        if (expected_joints_.empty() || heartbeat_timeout_sec_ <= 0.0 || hold_time_sec_ <= 0.0)
        {
            throw std::invalid_argument("실기체 게이트웨이 파라미터가 올바르지 않음");
        }

        controller_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
            controller_output_topic_, 10);
        canonical_joint_state_publisher_ = create_publisher<sensor_msgs::msg::JointState>(
            joint_state_output_topic_, rclcpp::SensorDataQoS());
        output_enabled_publisher_ = create_publisher<std_msgs::msg::Bool>(
            "/real/arm/output_enabled", rclcpp::QoS(1).reliable().transient_local());

        command_subscription_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
            command_input_topic_, 10,
            std::bind(&RealCommandGateway::on_command, this, std::placeholders::_1));
        heartbeat_subscription_ = create_subscription<std_msgs::msg::Empty>(
            heartbeat_topic_, 10,
            std::bind(&RealCommandGateway::on_heartbeat, this, std::placeholders::_1));
        home_subscription_ = create_subscription<std_msgs::msg::Empty>(
            "/arm/home", 10,
            [this](const std_msgs::msg::Empty::SharedPtr) { has_last_command_ = false; });
        joint_state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
            joint_state_input_topic_, rclcpp::SensorDataQoS(),
            std::bind(&RealCommandGateway::on_joint_state, this, std::placeholders::_1));
        ready_subscription_ = create_subscription<std_msgs::msg::Bool>(
            "/real/arm/hardware_ready", rclcpp::QoS(1).reliable().transient_local(),
            [this](const std_msgs::msg::Bool::SharedPtr message)
            {
                hardware_ready_ = message->data;
                last_ready_ = Clock::now();
                if (!hardware_ready_)
                {
                    enabled_ = false;
                    has_joint_state_ = false;
                }
            });

        enable_server_ = create_service<std_srvs::srv::SetBool>(
            enable_service_,
            std::bind(
                &RealCommandGateway::on_enable,
                this,
                std::placeholders::_1,
                std::placeholders::_2));

        watchdog_timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&RealCommandGateway::on_watchdog, this));

        RCLCPP_WARN(
            get_logger(),
            "실기체 출력은 기본 비활성화 상태임. 상태와 heartbeat 확인 후 '%s' 서비스를 호출할 것",
            enable_service_.c_str());
    }

private:
    using Clock = std::chrono::steady_clock;

    bool ready_fresh() const
    {
        return hardware_ready_ && Clock::now() - last_ready_ <= std::chrono::milliseconds(500);
    }
    bool heartbeat_fresh() const
    {
        return received_heartbeat_ &&
               Clock::now() - last_heartbeat_ <= std::chrono::duration<double>(heartbeat_timeout_sec_);
    }

    bool command_valid(const trajectory_msgs::msg::JointTrajectory &message) const
    {
        if (message.joint_names != expected_joints_ || message.points.empty())
        {
            return false;
        }
        for (const auto &point : message.points)
        {
            if (point.positions.size() != expected_joints_.size())
            {
                return false;
            }
            if (!std::all_of(point.positions.begin(), point.positions.end(),
                             [](double value) { return std::isfinite(value); }))
            {
                return false;
            }
        }
        return true;
    }

    void on_command(const trajectory_msgs::msg::JointTrajectory::SharedPtr message)
    {
        if (!enabled_ || !heartbeat_fresh() || !ready_fresh() || !state_fresh())
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "실기체 출력이 비활성화되었거나 PC heartbeat가 없어 명령을 차단함");
            return;
        }
        if (!message || !command_valid(*message))
        {
            RCLCPP_WARN(get_logger(), "실기체 trajectory 형식이 잘못되어 명령을 차단함");
            return;
        }

        auto output = *message;
        output.header.stamp.sec = 0;
        output.header.stamp.nanosec = 0;
        // 발행 시각만 바뀐 동일 궤적은 컨트롤러의 이동 시작점을 초기화하지 않는다.
        if (has_last_command_ && output == last_command_)
        {
            return;
        }
        controller_publisher_->publish(output);
        last_command_ = output;
        has_last_command_ = true;
        timeout_hold_sent_ = false;
    }

    void on_heartbeat(const std_msgs::msg::Empty::SharedPtr)
    {
        last_heartbeat_ = Clock::now();
        received_heartbeat_ = true;
        if (heartbeat_fresh())
        {
            timeout_hold_sent_ = false;
        }
    }

    void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr message)
    {
        if (!ready_fresh())
        {
            has_joint_state_ = false;
            return;
        }
        if (!message || message->name.size() != message->position.size())
        {
            return;
        }

        std::unordered_map<std::string, double> positions;
        for (std::size_t i = 0; i < message->name.size(); ++i)
        {
            positions[message->name[i]] = message->position[i];
        }

        std::vector<double> ordered;
        ordered.reserve(expected_joints_.size());
        for (const auto &joint : expected_joints_)
        {
            const auto it = positions.find(joint);
            if (it == positions.end() || !std::isfinite(it->second))
            {
                has_joint_state_ = false;
                return;
            }
            ordered.push_back(it->second);
        }
        latest_positions_ = std::move(ordered);
        has_joint_state_ = true;
        last_state_ = Clock::now();
        canonical_joint_state_publisher_->publish(*message);
    }

    void on_enable(
        const std_srvs::srv::SetBool::Request::SharedPtr request,
        std_srvs::srv::SetBool::Response::SharedPtr response)
    {
        if (!request->data)
        {
            publish_hold();
            enabled_ = false;
            response->success = true;
            response->message = "실기체 명령 출력을 비활성화함";
            return;
        }

        if (!state_fresh() || !heartbeat_fresh() || !ready_fresh())
        {
            response->success = false;
            response->message = "실기체 구동 준비, 관절 상태 또는 PC heartbeat가 준비되지 않음";
            return;
        }

        enabled_ = true;
        // 명시적 재활성화 뒤에는 같은 HOME 목표도 다시 전달한다.
        has_last_command_ = false;
        timeout_hold_sent_ = false;
        response->success = true;
        response->message = "실기체 명령 출력을 활성화함";
    }

    void on_watchdog()
    {
        if (!ready_fresh() || !state_fresh())
        {
            enabled_ = false;
            has_joint_state_ = false;
        }
        else if (enabled_ && !heartbeat_fresh() && !timeout_hold_sent_)
        {
            RCLCPP_ERROR(get_logger(), "PC heartbeat 시간 초과: 안전 범위 내 정지 목표를 적용함");
            publish_hold();
            timeout_hold_sent_ = true;
            enabled_ = false;
        }
        std_msgs::msg::Bool status;
        status.data = enabled_;
        output_enabled_publisher_->publish(status);
    }

    void publish_hold()
    {
        has_last_command_ = false;
        if (!ready_fresh() || !state_fresh())
        {
            RCLCPP_ERROR(get_logger(), "현재 관절 상태가 없어 hold 명령을 생성할 수 없음");
            return;
        }

        trajectory_msgs::msg::JointTrajectory trajectory;
        trajectory.joint_names = expected_joints_;
        trajectory_msgs::msg::JointTrajectoryPoint point;
        point.positions = latest_positions_;
        // 측정 여유 구간의 값을 그대로 명령하면 하드웨어 제한에 걸려 토크가 해제된다.
        for (std::size_t i = 0; i < point.positions.size(); ++i)
        {
            const double bounded = std::clamp(point.positions[i], hold_minimums_[i], hold_maximums_[i]);
            if (bounded != point.positions[i])
                RCLCPP_WARN(get_logger(), "관절 '%s' 정지 목표 %.6f → %.6f rad로 제한함",
                            expected_joints_[i].c_str(), point.positions[i], bounded);
            point.positions[i] = bounded;
        }
        point.time_from_start = rclcpp::Duration::from_seconds(hold_time_sec_);
        trajectory.points.push_back(point);
        controller_publisher_->publish(trajectory);
    }

    std::string command_input_topic_;
    bool state_fresh() const
    {
        return has_joint_state_ && Clock::now() - last_state_ <= std::chrono::milliseconds(500);
    }
    bool hardware_ready_{false};
    Clock::time_point last_ready_{};
    Clock::time_point last_state_{};
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_subscription_;
    std::string controller_output_topic_;
    std::string heartbeat_topic_;
    std::string joint_state_input_topic_;
    std::string joint_state_output_topic_;
    std::string enable_service_;
    std::vector<std::string> expected_joints_;
    std::vector<double> hold_minimums_, hold_maximums_;
    double heartbeat_timeout_sec_{0.5};
    double hold_time_sec_{0.2};

    bool enabled_{false};
    bool has_last_command_{false};
    trajectory_msgs::msg::JointTrajectory last_command_;
    bool received_heartbeat_{false};
    bool has_joint_state_{false};
    bool timeout_hold_sent_{false};
    Clock::time_point last_heartbeat_{};
    std::vector<double> latest_positions_;

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr controller_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr canonical_joint_state_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr output_enabled_publisher_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr command_subscription_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_subscription_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr home_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_subscription_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_server_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<RealCommandGateway>());
    }
    catch (const std::exception &error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("real_command_gateway"), "%s", error.what());
    }
    rclcpp::shutdown();
    return 0;
}
