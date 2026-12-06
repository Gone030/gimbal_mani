#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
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
        const auto action_input = declare_parameter<std::string>(
            "action_input", "/real/arm/follow_joint_trajectory");
        const auto controller_action = declare_parameter<std::string>(
            "controller_action", "/real/arm_controller/follow_joint_trajectory");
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
        controller_action_ = rclcpp_action::create_client<TrajectoryAction>(this, controller_action);
        trajectory_action_ = rclcpp_action::create_server<TrajectoryAction>(
            this, action_input,
            [this](const rclcpp_action::GoalUUID &, const std::shared_ptr<const TrajectoryAction::Goal> &goal) {
                if (action_relay_ || !output_allowed() || !controller_action_->action_server_is_ready() ||
                    !action_command_valid(goal->trajectory))
                {
                    return rclcpp_action::GoalResponse::REJECT;
                }
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [this](const std::shared_ptr<ServerGoal> &goal) {
                return action_relay_ && action_relay_->upstream == goal ?
                    rclcpp_action::CancelResponse::ACCEPT : rclcpp_action::CancelResponse::REJECT;
            },
            [this](const std::shared_ptr<ServerGoal> &goal) { forward_action(goal); });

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
    using TrajectoryAction = control_msgs::action::FollowJointTrajectory;
    using ServerGoal = rclcpp_action::ServerGoalHandle<TrajectoryAction>;
    using ControllerGoal = rclcpp_action::ClientGoalHandle<TrajectoryAction>;

    struct ActionRelay
    {
        std::shared_ptr<ServerGoal> upstream;
        ControllerGoal::SharedPtr downstream;
        Clock::time_point accepted_at;
        Clock::time_point stop_at{};
        std::string stop_reason;
    };

    bool output_allowed() const
    {
        return enabled_ && heartbeat_fresh() && ready_fresh() && state_fresh();
    }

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

    bool action_command_valid(const trajectory_msgs::msg::JointTrajectory &message) const
    {
        if (!command_valid(message) || message.points.size() > 2)
        {
            return false;
        }
        const auto &point = message.points.back();
        if (!point.velocities.empty() || !point.accelerations.empty() || !point.effort.empty() ||
            point.time_from_start.sec < 0 || point.time_from_start.nanosec >= 1000000000 ||
            (point.time_from_start.sec == 0 && point.time_from_start.nanosec == 0))
        {
            return false;
        }
        if (message.points.size() == 2)
        {
            // 시작과 끝 위치가 같을 때만 즉시 목표 적용을 허용한다.
            const auto &start = message.points.front();
            if (start.positions != point.positions || !start.velocities.empty() ||
                !start.accelerations.empty() || !start.effort.empty() ||
                start.time_from_start.sec != 0 || start.time_from_start.nanosec != 0)
            {
                return false;
            }
        }
        // 정지 목표의 미세한 안쪽 여유 때문에 원래 범위의 끝을 거부하지 않는다.
        constexpr double epsilon_rad = 1e-8;
        for (std::size_t i = 0; i < expected_joints_.size(); ++i)
        {
            if (point.positions[i] < hold_minimums_[i] - epsilon_rad ||
                point.positions[i] > hold_maximums_[i] + epsilon_rad)
            {
                RCLCPP_WARN(get_logger(), "실기체 액션 목표의 %s 관절이 명령 범위 밖입니다.", expected_joints_[i].c_str());
                return false;
            }
        }
        return true;
    }

    void forward_action(const std::shared_ptr<ServerGoal> &goal)
    {
        if (action_relay_ || !output_allowed())
        {
            auto result = std::make_shared<TrajectoryAction::Result>();
            result->error_code = TrajectoryAction::Result::INVALID_GOAL;
            result->error_string = "실기체 액션의 출력 조건이 해제됐습니다.";
            goal->abort(result);
            return;
        }
        auto relay = std::make_shared<ActionRelay>();
        relay->upstream = goal;
        relay->accepted_at = Clock::now();
        action_relay_ = relay;
        has_last_command_ = false;

        // 관절 제어기의 기존 도달 오차와 유예 시간을 사용한다.
        TrajectoryAction::Goal downstream;
        downstream.trajectory = goal->get_goal()->trajectory;
        downstream.trajectory.header.stamp.sec = 0;
        downstream.trajectory.header.stamp.nanosec = 0;
        rclcpp_action::Client<TrajectoryAction>::SendGoalOptions options;
        options.goal_response_callback = [this, relay](const ControllerGoal::SharedPtr &handle) {
            if (!handle)
            {
                finish_action(relay, rclcpp_action::ResultCode::ABORTED, nullptr, "실기체 관절 제어기가 목표를 거부했습니다.");
                return;
            }
            relay->downstream = handle;
            if (!relay->stop_reason.empty())
            {
                cancel_controller_goal(relay);
                if (ready_fresh() && state_fresh())
                {
                    publish_hold();
                }
            }
        };
        options.result_callback = [this, relay](const ControllerGoal::WrappedResult &result) {
            finish_action(relay, result.code, result.result, "실기체 관절 제어기 결과를 받지 못했습니다.");
        };
        try
        {
            controller_action_->async_send_goal(downstream, options);
        }
        catch (const std::exception &error)
        {
            finish_action(relay, rclcpp_action::ResultCode::ABORTED, nullptr, error.what());
        }
    }

    void respond_action(const std::shared_ptr<ActionRelay> &relay, rclcpp_action::ResultCode code,
        const std::shared_ptr<TrajectoryAction::Result> &controller_result, const std::string &message)
    {
        if (!relay->upstream->is_active())
        {
            return;
        }
        auto result = controller_result ? std::make_shared<TrajectoryAction::Result>(*controller_result) :
            std::make_shared<TrajectoryAction::Result>();
        if (!relay->stop_reason.empty() || !controller_result)
        {
            result->error_code = TrajectoryAction::Result::INVALID_GOAL;
            result->error_string = relay->stop_reason.empty() ? message : relay->stop_reason;
        }
        if (relay->upstream->is_canceling())
        {
            relay->upstream->canceled(result);
        }
        else if (code == rclcpp_action::ResultCode::SUCCEEDED &&
            result->error_code == TrajectoryAction::Result::SUCCESSFUL)
        {
            relay->upstream->succeed(result);
        }
        else
        {
            relay->upstream->abort(result);
        }
    }

    void finish_action(const std::shared_ptr<ActionRelay> &relay, rclcpp_action::ResultCode code,
        const std::shared_ptr<TrajectoryAction::Result> &controller_result, const std::string &message)
    {
        respond_action(relay, code, controller_result, message);
        action_relay_.reset();
    }

    void cancel_controller_goal(const std::shared_ptr<ActionRelay> &relay)
    {
        if (!relay->downstream)
        {
            return;
        }
        try
        {
            controller_action_->async_cancel_goal(relay->downstream);
        }
        catch (const std::exception &error)
        {
            RCLCPP_WARN(get_logger(), "실기체 관절 제어기 액션 취소 요청 실패: %s", error.what());
        }
    }

    void stop_action(const std::string &reason)
    {
        if (!action_relay_ || !action_relay_->stop_reason.empty())
        {
            return;
        }
        action_relay_->stop_reason = reason;
        action_relay_->stop_at = Clock::now();
        cancel_controller_goal(action_relay_);
    }

    void on_command(const trajectory_msgs::msg::JointTrajectory::SharedPtr message)
    {
        if (action_relay_ || !output_allowed())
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
            stop_action("실기체 명령 출력이 비활성화됐습니다.");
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
            stop_action("실기체 상태 수신이 끊겼습니다.");
            enabled_ = false;
            has_joint_state_ = false;
        }
        else if (enabled_ && !heartbeat_fresh() && !timeout_hold_sent_)
        {
            stop_action("PC heartbeat 시간이 초과됐습니다.");
            RCLCPP_ERROR(get_logger(), "PC heartbeat 시간 초과: 안전 범위 내 정지 목표를 적용함");
            publish_hold();
            timeout_hold_sent_ = true;
            enabled_ = false;
        }
        if (action_relay_)
        {
            if (action_relay_->upstream->is_canceling() && action_relay_->stop_reason.empty())
            {
                stop_action("실기체 궤적이 취소됐습니다.");
                publish_hold();
            }
            else if (!action_relay_->downstream && action_relay_->stop_reason.empty() &&
                Clock::now() - action_relay_->accepted_at >= std::chrono::seconds(2))
            {
                stop_action("실기체 관절 제어기의 목표 수락 응답이 없습니다.");
                publish_hold();
                enabled_ = false;
            }
            if (!action_relay_->stop_reason.empty() && Clock::now() - action_relay_->stop_at >= std::chrono::seconds(1))
            {
                // 하위 목표의 종료가 확인될 때까지 새 목표를 막고 상위 요청에는 실패를 알린다.
                respond_action(action_relay_, rclcpp_action::ResultCode::ABORTED, nullptr, action_relay_->stop_reason);
            }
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
    rclcpp_action::Client<TrajectoryAction>::SharedPtr controller_action_;
    rclcpp_action::Server<TrajectoryAction>::SharedPtr trajectory_action_;
    std::shared_ptr<ActionRelay> action_relay_;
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
