#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

class JointTrajectoryRouter final : public rclcpp::Node
{
public:
    JointTrajectoryRouter()
        : Node("joint_trajectory_router")
    {
        input_topic_ = declare_parameter<std::string>(
            "input_topic", "/joint_trajectory_in/arm");
        simulation_output_topic_ = declare_parameter<std::string>(
            "simulation_output_topic", "/arm_controller/joint_trajectory");
        real_output_topic_ = declare_parameter<std::string>(
            "real_output_topic", "/real/arm/trajectory_cmd");
        heartbeat_topic_ = declare_parameter<std::string>(
            "heartbeat_topic", "/real/arm/heartbeat");
        mode_ = declare_parameter<std::string>("mode", "sim_only");
        allowed_joints_ = declare_parameter<std::vector<std::string>>(
            "allowed_joints", std::vector<std::string>{});
        heartbeat_hz_ = declare_parameter<double>("heartbeat_hz", 10.0);
        minimums_ = declare_parameter<std::vector<double>>("joint_min_positions", std::vector<double>{});
        maximums_ = declare_parameter<std::vector<double>>("joint_max_positions", std::vector<double>{});
        if (!minimums_.empty() || !maximums_.empty())
        {
            if (minimums_.size() != allowed_joints_.size() || maximums_.size() != allowed_joints_.size())
                throw std::invalid_argument("라우터 관절 제한 배열 크기가 다르다");
            for (std::size_t i = 0; i < minimums_.size(); ++i)
                if (!std::isfinite(minimums_[i]) || !std::isfinite(maximums_[i]) || minimums_[i] > maximums_[i])
                    throw std::invalid_argument("라우터 관절 제한이 유효하지 않다");
        }

        if (mode_ != "sim_only" && mode_ != "real_only" && mode_ != "mirror")
        {
            throw std::invalid_argument("mode는 sim_only, real_only, mirror 중 하나여야 함");
        }
        if (allowed_joints_.empty())
        {
            throw std::invalid_argument("allowed_joints가 비어 있으면 명령 라우터를 시작할 수 없음");
        }

        for (const auto &joint : allowed_joints_)
        {
            if (!allowed_set_.insert(joint).second)
            {
                throw std::invalid_argument("allowed_joints에 중복 관절이 있음: " + joint);
            }
        }

        simulation_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
            simulation_output_topic_, 10);
        real_publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
            real_output_topic_, 10);
        heartbeat_publisher_ = create_publisher<std_msgs::msg::Empty>(heartbeat_topic_, 10);

        trajectory_subscription_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
            input_topic_, 10,
            std::bind(&JointTrajectoryRouter::on_trajectory, this, std::placeholders::_1));

        const double safe_hz = std::clamp(heartbeat_hz_, 1.0, 100.0);
        heartbeat_timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::duration<double>(1.0 / safe_hz)),
            std::bind(&JointTrajectoryRouter::publish_heartbeat, this));

        RCLCPP_INFO(
            get_logger(),
            "ARM 명령 라우터 시작: mode=%s, sim='%s', real='%s'",
            mode_.c_str(), simulation_output_topic_.c_str(), real_output_topic_.c_str());
    }

private:
    bool uses_simulation() const
    {
        return mode_ == "sim_only" || mode_ == "mirror";
    }

    bool uses_real_hardware() const
    {
        return mode_ == "real_only" || mode_ == "mirror";
    }

    bool normalize_trajectory(
        const trajectory_msgs::msg::JointTrajectory &input,
        trajectory_msgs::msg::JointTrajectory &output)
    {
        if (input.points.empty() || input.joint_names.size() != allowed_joints_.size())
        {
            RCLCPP_WARN(get_logger(), "관절 수가 다르거나 trajectory point가 없어 명령을 거부함");
            return false;
        }

        std::unordered_map<std::string, std::size_t> indices;
        for (std::size_t i = 0; i < input.joint_names.size(); ++i)
        {
            const auto &name = input.joint_names[i];
            if (!allowed_set_.count(name) || !indices.emplace(name, i).second)
            {
                RCLCPP_WARN(get_logger(), "허용되지 않았거나 중복된 관절 '%s'", name.c_str());
                return false;
            }
        }

        output.header = input.header;
        // Gazebo 시간과 Raspberry Pi 시스템 시간이 다르므로 양쪽 모두 수신 즉시 시작하게 한다.
        output.header.stamp.sec = 0;
        output.header.stamp.nanosec = 0;
        output.joint_names = allowed_joints_;
        output.points.resize(input.points.size());

        for (std::size_t point_index = 0; point_index < input.points.size(); ++point_index)
        {
            const auto &source = input.points[point_index];
            auto &target = output.points[point_index];
            const std::size_t count = input.joint_names.size();
            if (source.positions.size() != count)
            {
                RCLCPP_WARN(get_logger(), "positions 크기가 joint_names와 달라 명령을 거부함");
                return false;
            }

            const auto optional_size_valid = [count](const auto &values)
            {
                return values.empty() || values.size() == count;
            };
            if (!optional_size_valid(source.velocities) ||
                !optional_size_valid(source.accelerations) ||
                !optional_size_valid(source.effort))
            {
                RCLCPP_WARN(get_logger(), "trajectory 선택 필드의 배열 크기가 잘못됨");
                return false;
            }

            target.time_from_start = source.time_from_start;
            target.positions.resize(count);
            if (!source.velocities.empty())
            {
                target.velocities.resize(count);
            }
            if (!source.accelerations.empty())
            {
                target.accelerations.resize(count);
            }
            if (!source.effort.empty())
            {
                target.effort.resize(count);
            }

            for (std::size_t output_index = 0; output_index < count; ++output_index)
            {
                const std::size_t input_index = indices.at(allowed_joints_[output_index]);
                const double position = source.positions[input_index];
                if (!std::isfinite(position))
                {
                    RCLCPP_WARN(get_logger(), "유한하지 않은 관절 위치가 있어 명령을 거부함");
                    return false;
                }
                target.positions[output_index] = position;
                // 범위를 넘으면 한쪽만 전달하거나 값을 자르지 않고 양쪽 명령을 거부한다.
                if (!minimums_.empty() &&
                    (position < minimums_[output_index] || position > maximums_[output_index]))
                {
                    RCLCPP_WARN(get_logger(), "관절 '%s'가 공통 안전 범위를 벗어나 명령을 거부함",
                                allowed_joints_[output_index].c_str());
                    return false;
                }
                if (!source.velocities.empty())
                {
                    target.velocities[output_index] = source.velocities[input_index];
                }
                if (!source.accelerations.empty())
                {
                    target.accelerations[output_index] = source.accelerations[input_index];
                }
                if (!source.effort.empty())
                {
                    target.effort[output_index] = source.effort[input_index];
                }
            }
        }
        return true;
    }

    void on_trajectory(const trajectory_msgs::msg::JointTrajectory::SharedPtr message)
    {
        trajectory_msgs::msg::JointTrajectory normalized;
        if (!message || !normalize_trajectory(*message, normalized))
        {
            return;
        }
        if (uses_simulation())
        {
            simulation_publisher_->publish(normalized);
        }
        if (uses_real_hardware())
        {
            real_publisher_->publish(normalized);
        }
    }

    void publish_heartbeat()
    {
        if (uses_real_hardware())
        {
            heartbeat_publisher_->publish(std_msgs::msg::Empty{});
        }
    }

    std::string input_topic_;
    std::string simulation_output_topic_;
    std::string real_output_topic_;
    std::string heartbeat_topic_;
    std::string mode_;
    std::vector<std::string> allowed_joints_;
    std::vector<double> minimums_, maximums_;
    std::unordered_set<std::string> allowed_set_;
    double heartbeat_hz_{10.0};

    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr simulation_publisher_;
    rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr real_publisher_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_publisher_;
    rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_subscription_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<JointTrajectoryRouter>());
    }
    catch (const std::exception &error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("joint_trajectory_router"), "%s", error.what());
    }
    rclcpp::shutdown();
    return 0;
}
