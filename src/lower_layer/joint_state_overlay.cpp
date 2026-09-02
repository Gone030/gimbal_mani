#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

class JointStateOverlay final : public rclcpp::Node
{
public:
    JointStateOverlay()
        : Node("joint_state_overlay")
    {
        base_topic_ = declare_parameter<std::string>("base_topic", "/joint_states");
        override_topic_ = declare_parameter<std::string>("override_topic", "/real/joint_states");
        output_topic_ = declare_parameter<std::string>(
            "output_topic", "/joint_states_authoritative");
        override_joints_ = declare_parameter<std::vector<std::string>>(
            "override_joints", std::vector<std::string>{});
        publish_hz_ = declare_parameter<double>("publish_hz", 50.0);
        override_timeout_sec_ = declare_parameter<double>("override_timeout_sec", 0.5);

        if (override_joints_.empty() || publish_hz_ <= 0.0 || override_timeout_sec_ <= 0.0)
        {
            throw std::invalid_argument("관절 상태 합성 파라미터가 올바르지 않음");
        }

        publisher_ = create_publisher<sensor_msgs::msg::JointState>(
            output_topic_, rclcpp::SensorDataQoS());
        base_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
            base_topic_, rclcpp::SensorDataQoS(),
            std::bind(&JointStateOverlay::on_base, this, std::placeholders::_1));
        override_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
            override_topic_, rclcpp::SensorDataQoS(),
            std::bind(&JointStateOverlay::on_override, this, std::placeholders::_1));

        const double safe_hz = std::clamp(publish_hz_, 1.0, 200.0);
        timer_ = create_wall_timer(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::duration<double>(1.0 / safe_hz)),
            std::bind(&JointStateOverlay::publish, this));
    }

private:
    static bool structurally_valid(const sensor_msgs::msg::JointState &message)
    {
        return !message.name.empty() && message.name.size() == message.position.size();
    }

    void on_base(const sensor_msgs::msg::JointState::SharedPtr message)
    {
        if (message && structurally_valid(*message))
        {
            base_state_ = *message;
            has_base_ = true;
        }
    }

    void on_override(const sensor_msgs::msg::JointState::SharedPtr message)
    {
        if (!message || !structurally_valid(*message))
        {
            return;
        }

        std::unordered_map<std::string, double> received;
        for (std::size_t i = 0; i < message->name.size(); ++i)
        {
            if (std::isfinite(message->position[i]))
            {
                received[message->name[i]] = message->position[i];
            }
        }

        for (const auto &joint : override_joints_)
        {
            if (!received.count(joint))
            {
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 2000,
                    "실기체 관절 상태에 필수 관절 '%s'가 없음", joint.c_str());
                return;
            }
        }

        override_positions_ = std::move(received);
        override_received_at_ = std::chrono::steady_clock::now();
        has_override_ = true;
    }

    void publish()
    {
        if (!has_base_ || !has_override_)
        {
            return;
        }

        const double age = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - override_received_at_).count();
        if (age > override_timeout_sec_)
        {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "실기체 관절 상태가 %.3f초 동안 갱신되지 않아 합성 상태 발행을 중단함", age);
            return;
        }

        auto output = base_state_;
        output.header.stamp = now();
        std::unordered_map<std::string, std::size_t> output_indices;
        for (std::size_t i = 0; i < output.name.size(); ++i)
        {
            output_indices[output.name[i]] = i;
        }

        for (const auto &joint : override_joints_)
        {
            const double position = override_positions_.at(joint);
            const auto found = output_indices.find(joint);
            if (found != output_indices.end())
            {
                output.position[found->second] = position;
                if (found->second < output.velocity.size())
                {
                    output.velocity[found->second] = 0.0;
                }
                if (found->second < output.effort.size())
                {
                    output.effort[found->second] = 0.0;
                }
            }
            else
            {
                output.name.push_back(joint);
                output.position.push_back(position);
                if (!output.velocity.empty())
                {
                    output.velocity.push_back(0.0);
                }
                if (!output.effort.empty())
                {
                    output.effort.push_back(0.0);
                }
            }
        }
        publisher_->publish(output);
    }

    std::string base_topic_;
    std::string override_topic_;
    std::string output_topic_;
    std::vector<std::string> override_joints_;
    double publish_hz_{50.0};
    double override_timeout_sec_{0.5};
    bool has_base_{false};
    bool has_override_{false};
    sensor_msgs::msg::JointState base_state_;
    std::unordered_map<std::string, double> override_positions_;
    std::chrono::steady_clock::time_point override_received_at_;

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr base_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr override_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    try
    {
        rclcpp::spin(std::make_shared<JointStateOverlay>());
    }
    catch (const std::exception &error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("joint_state_overlay"), "%s", error.what());
    }
    rclcpp::shutdown();
    return 0;
}
